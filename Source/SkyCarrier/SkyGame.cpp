#include "SkyGame.h"
#include "FormationPawn.h"

#include "CanvasItem.h"
#include "Carrier.h"
#include "Components/VolumetricCloudComponent.h"
#include "Cesium3DTileset.h"
#include "CesiumGeoreference.h"
#include "CesiumIonRasterOverlay.h"
#include "Drone.h"
#include "Engine/Canvas.h"
#include "Engine/Font.h"
#include "Engine/StaticMeshActor.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Missile.h"
#include "Fonts/FontMeasure.h"
#include "Fonts/SlateFontInfo.h"
#include "Framework/Application/SlateApplication.h"
#include "UObject/ConstructorHelpers.h"

#include <algorithm>

ASkyGameMode::ASkyGameMode()
{
	DefaultPawnClass = FParse::Param(FCommandLine::Get(), TEXT("FormationLab")) ? AFormationPawn::StaticClass() : ACarrier::StaticClass();
	HUDClass = ASkyHUD::StaticClass();
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> City(TEXT("/Game/Materials/M_City"));
	CityMaterial = City.Object;
}

void ASkyGameMode::StartPlay()
{
	if (FParse::Param(FCommandLine::Get(), TEXT("FormationLab")))
	{
		Super::StartPlay();
		return;
	}
	// The real Earth is streamed with a private token. Without one the map keeps its plain sea.
	FString Token;
	FFileHelper::LoadFileToString(Token, *(FPaths::ProjectDir() / TEXT("cesium_token.txt")), FFileHelper::EHashOptions::None, FILEREAD_Silent);
	Token.TrimStartAndEndInline();
	if (!Token.IsEmpty() && !FParse::Param(FCommandLine::Get(), TEXT("NoEarth"))) // tests side by side would fight over the map cache
	{
		for (TActorIterator<AStaticMeshActor> It(GetWorld()); It; ++It)
		{
			if (It->ActorHasTag("Sea"))
			{
				It->Destroy();
			}
		}
		// West of Yeouido at 2.5 km, X is east: up the Han river with City Hall 7 km ahead. The ground stands on a geoid 23 m above the ellipsoid.
		// shortcut: the world stays flat while the Earth curves away, 200 m at 50 km. Move the origin along if flights get longer.
		ACesiumGeoreference::GetDefaultGeoreference(this)->SetOriginLongitudeLatitudeHeight(FVector(126.90, 37.54, 23));
		const auto Stream = [&](int64 Asset, int64 Photos, UMaterialInterface* Material)
		{
			ACesium3DTileset* Tiles = GetWorld()->SpawnActorDeferred<ACesium3DTileset>(ACesium3DTileset::StaticClass(), FTransform::Identity);
			Tiles->SetTilesetSource(ETilesetSource::FromCesiumIon);
			Tiles->SetIonAssetID(Asset);
			Tiles->SetIonAccessToken(Token);
			FString FleetPath;
			const bool bTerrain = Asset == 1 &&
				(FParse::Param(FCommandLine::Get(), TEXT("Duel")) || FParse::Param(FCommandLine::Get(), TEXT("Hierarchy"))) &&
				FParse::Param(FCommandLine::Get(), TEXT("JointStack")) &&
				!FParse::Param(FCommandLine::Get(), TEXT("NoTerrainSafety")) &&
				(FParse::Param(FCommandLine::Get(), TEXT("Hierarchy")) ||
				 FParse::Value(FCommandLine::Get(), TEXT("FleetModel="), FleetPath) ||
				 FPaths::FileExists(FPaths::ProjectSavedDir() / TEXT("Hierarchy/fleet.txt")));
			Tiles->SetCreatePhysicsMeshes(bTerrain);
			if (Material) { Tiles->SetMaterial(Material); }
			if (Photos)
			{
				UCesiumIonRasterOverlay* Overlay = NewObject<UCesiumIonRasterOverlay>(Tiles, "Photos");
				Overlay->IonAssetID = Photos;
				Overlay->IonAccessToken = Token;
				Tiles->AddInstanceComponent(Overlay);
			}
			Tiles->FinishSpawning(FTransform::Identity);
			Tiles->RegisterAllComponents(); // the photos stay off until their component is registered
		};
		Stream(1, 2, nullptr);          // Cesium World Terrain with Bing aerial photos
		Stream(96188, 0, CityMaterial); // OpenStreetMap buildings. Google's photorealistic tiles are flat over Seoul.
		for (TActorIterator<ACarrier> It(GetWorld()); It; ++It)
		{
			It->SetActorLocation(FVector(0, 0, 250000));
		}
		for (TActorIterator<AVolumetricCloud> It(GetWorld()); It; ++It)
		{
			// Above the ship, below it the deck would hide the city.
			UVolumetricCloudComponent* Clouds = It->FindComponentByClass<UVolumetricCloudComponent>();
			Clouds->SetLayerBottomAltitude(4.5f);
		}
	}
	Super::StartPlay();
}

ASkyHUD::ASkyHUD()
{
	// Canvas silently skips text whose font is not a UFont. Slate falls back to its own Korean glyphs.
	static ConstructorHelpers::FObjectFinder<UFont> Finder(TEXT("/Engine/EngineFonts/Roboto"));
	Font = Finder.Object;
	static ConstructorHelpers::FObjectFinder<UFont> Figures(TEXT("/Engine/EngineFonts/DroidSansMono"));
	Mono = Figures.Object;
}

namespace
{
// The green of a head-up display for the ship, pale blue for its drones, red for the enemy and for danger. Danger also carries a sign.
const FLinearColor Bright(0.24f, 1, 0.42f), Dim(0.24f, 1, 0.42f, 0.66f), Ally(0.32f, 0.92f, 1), Red(1, 0.10f, 0.05f), Plate(0.004f, 0.006f, 0.01f, 0.58f);
const TCHAR* const PaceNames[flight::Paces] = { TEXT(""), TEXT(" 저속"), TEXT(" 순항"), TEXT(" 전속") };
const TCHAR* const MoveNames[flight::Moves] = { TEXT("규칙"), TEXT("정면"), TEXT("측면"), TEXT("빈 표적"), TEXT("엄호"), TEXT("회피") };
}

void ASkyHUD::Label(const FString& Text, float X, float Y, int32 Size, const FLinearColor& Color, bool bCentered)
{
	const float Scale = Canvas->ClipY / 1080;
	FCanvasTextItem Item(FVector2D(X, Y), FText::FromString(Text), FSlateFontInfo(Font, FMath::Max(8, FMath::RoundToInt(Size * Scale)), "Bold"), Color);
	Item.EnableShadow(FLinearColor(0, 0, 0, 0.7f));
	Item.bCentreX = bCentered;
	Canvas->DrawItem(Item);
}

void ASkyHUD::Readout(const FString& Text, float X, float Y, int32 Size, const FLinearColor& Color, bool bRight)
{
	const FSlateFontInfo Face(Mono, FMath::Max(8, FMath::RoundToInt(Size * Canvas->ClipY / 1080)));
	FCanvasTextItem Item(FVector2D(X, Y), FText::FromString(Text), Face, Color);
	Item.EnableShadow(FLinearColor(0, 0, 0, 0.7f));
	if (bRight) { Item.Position.X -= FSlateApplication::Get().GetRenderer()->GetFontMeasureService()->Measure(Text, Face).X; }
	Canvas->DrawItem(Item);
}

void ASkyHUD::Bar(float X, float Y, float Width, float Fraction, const FLinearColor& Color)
{
	const float Scale = Canvas->ClipY / 1080;
	DrawRect(FLinearColor(1, 1, 1, 0.2f), X, Y, Width, 5 * Scale);
	DrawRect(Color, X, Y, Width * FMath::Clamp(Fraction, 0.f, 1.f), 5 * Scale);
}

void ASkyHUD::Scope(const ACarrier* Ship, float X, float Y, float Radius)
{
	const float Scale = Canvas->ClipY / 1080;
	const double Now = GetWorld()->GetTimeSeconds();
	const flight::Battle& Battle = *Ship->Battle;
	const FVector Here = Ship->GetActorLocation();
	const FLinearColor Faint(Bright.R * 0.35f, Bright.G * 0.35f, Bright.B * 0.35f);

	// The shortest scale that shows every track.
	double Farthest = 0, Look = 0; // the last time it heard from any
	for (const auto& [Id, Track] : Battle.radar.tracks) { Look = FMath::Max(Look, Track.seen); Farthest = FMath::Max(Farthest, FVector::Dist2D(Centimetres(Track.at), Here) / 100); }
	double Range = flight::Radar::Range;
	for (const double Shorter : { 28000., 20000., 14000., 10000., 6000. }) { if (Farthest > 0 && Farthest < Shorter * 0.95) { Range = Shorter; } }

	if (Now >= NextPoint)
	{
		NextPoint = Now + 1;
		for (auto It = Paths.CreateIterator(); It; ++It) { if (!Battle.radar.tracks.count(It.Key())) { It.RemoveCurrent(); } }
		for (const auto& [Id, Track] : Battle.radar.tracks)
		{
			TArray<FVector>& Path = Paths.FindOrAdd(Id);
			Path.Add(Centimetres(Track.at));
			if (Path.Num() > 12) { Path.RemoveAt(0); }
		}
	}

	const auto Ring = [&](float R, const FLinearColor& Color, float Thick)
	{
		for (int32 I = 0; I < 60; ++I)
		{
			const float A = I * UE_TWO_PI / 60, B = (I + 1) * UE_TWO_PI / 60;
			Stroke(FVector2D(X + R * FMath::Cos(A), Y + R * FMath::Sin(A)), FVector2D(X + R * FMath::Cos(B), Y + R * FMath::Sin(B)), Color, Thick);
		}
	};
	FCanvasNGonItem Back(FVector2D(X, Y), FVector2D(Radius), 60, FLinearColor(0.004f, 0.05f, 0.015f, 0.72f));
	Back.BlendMode = SE_BLEND_Translucent;
	Canvas->DrawItem(Back);
	const float Yaw = Ship->GetActorRotation().Yaw;
	const FRotator Heading(0, Yaw, 0);
	const auto Out = [&](float Degrees, float R) { return FVector2D(X + R * FMath::Sin(FMath::DegreesToRadians(Degrees)), Y - R * FMath::Cos(FMath::DegreesToRadians(Degrees))); };
	for (int32 I = 1; I < 4; ++I) { Ring(Radius * I / 4, Faint, 1); }
	for (int32 I = 0; I < 12; ++I)
	{
		// Compass directions. X is east, so north is a yaw of -90.
		const float Bearing = I * 30 - (Yaw + 90);
		Stroke(Out(Bearing, Radius / 4), Out(Bearing, Radius), Faint, 1);
		if (I % 3 == 0)
		{
			const TCHAR* Names[] = { TEXT("N"), TEXT("E"), TEXT("S"), TEXT("W") };
			const FVector2D P = Out(Bearing, Radius + 13 * Scale);
			Readout(Names[I / 3], P.X - 5 * Scale, P.Y - 10 * Scale, 14, Bright);
		}
	}
	Ring(Radius, Bright, 1.5f);
	for (int32 I = 1; I <= 4; ++I) { Readout(FString::Printf(TEXT("%g"), Range / 4000 * I), X + 3 * Scale, Y - Radius * I / 4 + 1 * Scale, 11, Dim); }

	const auto Place = [&](const FVector& World, bool& bInside) // bow up, clamped to the rim
	{
		const FVector V = Heading.UnrotateVector(World - Here) / (Range * 100) * Radius;
		bInside = V.SizeSquared2D() < Radius * Radius;
		return FVector2D(X, Y) + FVector2D(V.Y, -V.X).GetClampedToMaxSize(Radius);
	};
	bool bInside;
	// A small aircraft that points where it flies.
	const auto Dart = [&](const FVector& World, const FVector& Velocity, float Size, const FLinearColor& Color)
	{
		const FVector2D P = Place(World, bInside);
		const FVector V = Heading.UnrotateVector(Velocity).GetSafeNormal2D();
		const FVector2D Ahead = FVector2D(V.Y, -V.X) * Size * Scale, Side(-Ahead.Y, Ahead.X);
		FCanvasTriangleItem Wings(P + Ahead, P - Ahead * 0.7f + Side * 0.8f, P - Ahead * 0.7f - Side * 0.8f, GWhiteTexture);
		Wings.SetColor(Color);
		Canvas->DrawItem(Wings);
		return P;
	};
	// Which way the player looks.
	const float View = PlayerOwner->PlayerCameraManager->GetCameraRotation().Yaw - Yaw, Wide = PlayerOwner->PlayerCameraManager->GetFOVAngle() / 2;
	for (const float Side : { -1.f, 1.f }) { Stroke(FVector2D(X, Y), Out(View + Side * Wide, Radius), FLinearColor(Bright.R * 0.6f, Bright.G * 0.6f, Bright.B * 0.6f), 1); }
	for (TActorIterator<ADrone> It(GetWorld()); It; ++It)
	{
		const flight::Body* Body = It->bHostile || !It->IsAlive() ? nullptr : Battle.body(It->GetId());
		if (Body) { Dart(It->GetActorLocation(), Centimetres(Body->velocity), It->GetWing() == Ship->Selected ? 5 : 3.2f, Ally); }
	}
	for (const auto& [Id, Track] : Battle.radar.tracks)
	{
		const FLinearColor Color = Look - Track.seen > 1 ? FLinearColor(Red.R * 0.45f, Red.G * 0.45f, Red.B * 0.45f) : Red; // no echo lately, only reckoned on
		const FVector At = Centimetres(Track.at);
		if (const TArray<FVector>* Path = Paths.Find(Id))
		{
			for (int32 I = 1; I < Path->Num(); ++I)
			{
				bool bFrom, bTo;
				const FVector2D From = Place((*Path)[I - 1], bFrom), To = Place((*Path)[I], bTo);
				const float Old = 0.15f + 0.4f * I / Path->Num();
				if (bFrom && bTo) { Stroke(From, To, FLinearColor(Red.R * Old, Red.G * Old, Red.B * Old), 1); }
			}
		}
		Dart(At, Centimetres(Track.velocity), 5, Color);
	}
	int32 Missiles = 0;
	for (TActorIterator<AMissile> It(GetWorld()); It; ++It)
	{
		const flight::Missile* Missile = It->IsLive() ? Battle.missile(It->GetId()) : nullptr;
		if (!Missile || !Missile->hostile) { continue; }
		++Missiles;
		const FVector2D P = Place(It->GetActorLocation(), bInside);
		const float R = 4 * Scale;
		const FLinearColor Amber(1, 0.6f, 0.05f);
		Stroke(P - FVector2D(R, R), P + FVector2D(R, R), Amber, 1.5f);
		Stroke(P - FVector2D(R, -R), P + FVector2D(R, -R), Amber, 1.5f);
	}
	if (Ship->Rival && Ship->Rival->Defense.Hull > 0)
	{
		const FVector2D P = Dart(Ship->Rival->GetActorLocation(), Ship->Rival->Velocity, 9, Red);
		Readout(FString::Printf(TEXT("%.0f"), FVector::Dist2D(Ship->Rival->GetActorLocation(), Here) / 100000), P.X + 10 * Scale, P.Y - 8 * Scale, 13, Red);
	}
	const FVector2D Nose(X, Y - 7 * Scale); // the ship itself
	for (const float Side : { -1.f, 1.f }) { Stroke(Nose, FVector2D(X + Side * 9 * Scale, Y + 4 * Scale), Bright, 2); }

	const float Head = Y - Radius - 44 * Scale, Left = X - Radius;
	Readout(TEXT("TWS"), Left, Head, 16, Bright);
	Readout(FString::Printf(TEXT("%.0f km"), Range / 1000), X + Radius, Head, 16, Bright, true);
	Readout(FString::Printf(TEXT("TGT %02d"), int32(Battle.radar.tracks.size())), Left, Y + Radius - 14 * Scale, 14, Battle.radar.tracks.empty() ? Dim : Red);
	Readout(FString::Printf(TEXT("MSL %02d"), Missiles), X + Radius, Y + Radius - 14 * Scale, 14, Missiles ? Red : Dim, true);
}

void ASkyHUD::Stroke(const FVector2D& From, const FVector2D& To, const FLinearColor& Color, float Thickness)
{
	FCanvasLineItem Item(From, To);
	Item.SetColor(Color);
	Item.LineThickness = Thickness * Canvas->ClipY / 1080;
	Item.BlendMode = SE_BLEND_Translucent;
	Canvas->DrawItem(Item);
}

void ASkyHUD::Trace(const TArray<float>& Values, float X, float Y, float Width, float Height, float Low, float High, const FLinearColor& Color)
{
	// Slides on between two samples instead of jumping.
	const float Step = Width / (Samples - 1), Slide = (1 - (NextSample - GetWorld()->GetTimeSeconds()) / SamplePeriod) * Step;
	const auto Up = [&](float Value) { return Y + Height * (1 - FMath::Clamp((Value - Low) / (High - Low), 0.f, 1.f)); };
	const auto At = [&](int32 I) { return FVector2D(FMath::Clamp(X + Width - (Values.Num() - 1 - I) * Step - Slide, X, X + Width), Up(Values[I])); };
	const float Zero = Up(0);
	DrawRect(FLinearColor(1, 1, 1, 0.22f), X, Zero, Width, 1);
	for (int32 I = 1; I < Values.Num(); ++I)
	{
		const FVector2D A = At(I - 1), B = At(I);
		const float Edge = (A.Y + B.Y) / 2;
		DrawRect(FLinearColor(Color.R, Color.G, Color.B, Color.A * 0.3f), A.X, FMath::Min(Edge, Zero), B.X - A.X, FMath::Abs(Edge - Zero));
		if (Values[I - 1] != 0 || Values[I] != 0) { Stroke(A, B, Color, 2); }
	}
}

void ASkyHUD::Mind(const ACarrier* Ship, int32 Friends, int32 Foes)
{
	flight::Battle& Battle = *Ship->Battle;
	flight::Team& Team = Battle.team;
	const float Scale = Canvas->ClipY / 1080;
	const double Now = GetWorld()->GetTimeSeconds();

	Team.watch = Team.net != nullptr;
	for (const flight::Team::Thought& Thought : Team.thoughts)
	{
		const FOpinion* Before = Opinions.Find(Thought.id);
		if (Before && Before->Thought.move != Thought.move)
		{
			Changes.Insert(FString::Printf(TEXT("%5.1f초   드론 %d   %s → %s   %.0f%%"), Now, Thought.id, MoveNames[Before->Thought.move], MoveNames[Thought.move], Thought.odds[Thought.move] * 100), 0);
			Changes.SetNum(FMath::Min(Changes.Num(), 3));
		}
		Opinions.Add(Thought.id, { Now, Thought });
	}
	Team.thoughts.clear();
	for (auto It = Opinions.CreateIterator(); It; ++It)
	{
		if (Now - It.Value().When > 2 * flight::Team::Period) { It.RemoveCurrent(); } // out of the fight, or gone
	}
	float Mean[flight::Moves] = {};
	for (const auto& [Id, Opinion] : Opinions)
	{
		for (int32 I = 0; I < flight::Moves; ++I) { Mean[I] += Opinion.Thought.odds[I] / Opinions.Num(); }
	}
	// The gain Tests/TrainTeam.cpp rewards, of the battle as it stands.
	const int32 Lost = ACarrier::MaxStock - Ship->Stock - Battle.count(false), Against = Ship->Rival ? ACarrier::MaxStock : FMath::Max(1, Battle.kills + Battle.count(true));
	const float Gain = float(Battle.kills) / Against - 0.5f * Lost / ACarrier::MaxStock - 0.7f * (100 - Ship->Defense.Hull) / 100 + (Ship->Rival ? 0.7f * (100 - Ship->Rival->Defense.Hull) / 100 : 0);
	if (Now >= NextSample)
	{
		NextSample = Now + SamplePeriod;
		const auto Keep = [](TArray<float>& Values, float Value) { Values.Add(Value); if (Values.Num() > Samples) { Values.RemoveAt(0); } };
		for (int32 I = 0; I < flight::Moves; ++I) { Keep(Odds[I], Mean[I]); }
		Keep(Score, Gain);
	}

	// No panel: the picture only darkens towards the edge.
	const float EdgeAlpha = bDebugPanel ? 0.84f : 0.62f;
	const float MidAlpha = bDebugPanel ? 0.5f : 0.28f;
	const auto Corner = [&](float X, float Y, float Alpha) { return TTuple<FVector2D, FLinearColor>(FVector2D(X * Scale, Y), FLinearColor(0.002f, 0.004f, 0.008f, Alpha)); };
	const TTuple<FVector2D, FLinearColor> Corners[] = { Corner(0, 0, EdgeAlpha), Corner(0, Canvas->ClipY, EdgeAlpha), Corner(430, 0, MidAlpha), Corner(430, Canvas->ClipY, MidAlpha), Corner(800, 0, 0), Corner(800, Canvas->ClipY, 0) };
	TArray<FCanvasUVTri> Shade;
	for (int32 I = 0; I < 4; ++I)
	{
		FCanvasUVTri& Tri = Shade.AddDefaulted_GetRef();
		Tie(Tri.V0_Pos, Tri.V0_Color) = Corners[I];
		Tie(Tri.V1_Pos, Tri.V1_Color) = Corners[I + 1];
		Tie(Tri.V2_Pos, Tri.V2_Color) = Corners[I + 2];
	}
	FCanvasTriangleItem Fade(Shade, GWhiteTexture);
	Fade.BlendMode = SE_BLEND_Translucent;
	Canvas->DrawItem(Fade);

	const float Left = 40 * Scale, Plot = 116 * Scale, Width = 300 * Scale, Value = 430 * Scale;
	float Y = 34 * Scale;
	if (Team.net)
	{
		const auto Flag = [](const TCHAR* Name) { return FParse::Param(FCommandLine::Get(), Name); };
		const TCHAR* Stack = Flag(TEXT("RobustStack")) ? TEXT("RobustStack") : Flag(TEXT("ScratchStack")) ? TEXT("ScratchStack") : Flag(TEXT("PaceStack")) ? TEXT("PaceStack") : Flag(TEXT("JointStack")) ? TEXT("JointStack") : TEXT("LearnedStack");
		if (Battle.hierarchy && !bDebugPanel)
		{
			Label(TEXT("HMARL 전술 정책 추론"), Left, Y, 18, Bright);
			Label(Opinions.Num() ? FString::Printf(TEXT("활성 에이전트: %d기 | 추론 주기: 0.6s (1.7Hz)"), Opinions.Num()) : TEXT("교전 대기"), Left, Y + 28 * Scale, 14, Dim);
			Y += 62 * Scale;
		}
		else
		{
			if (Battle.hierarchy) { Stack = Battle.hierarchy->model.rounds ? TEXT("HMARL") : TEXT("HMARL 초기 정책"); }
			Label(FString::Printf(TEXT("전술 신경망   %s"), Stack), Left, Y, 18, Bright);
			Label(Opinions.Num() ? FString::Printf(TEXT("드론 %d대가 0.6초마다 판단 중"), Opinions.Num()) : TEXT("교전 대기"), Left, Y + 28 * Scale, 14, Dim);
			Y += 66 * Scale;
		}
		if (Team.link.enabled && (bDebugPanel || !Battle.hierarchy))
		{
			const auto& Link = Team.link;
			const TCHAR* Status = !Ship->bAutoLaunch ? TEXT("수동") : Ship->bRecall ? TEXT("귀환") :
				Ship->Outcome || Ship->Defense.Hull <= 0 ? TEXT("종료") : TEXT("학습 정책");
			const FString Dispatch = Battle.hierarchy
				? FString::Printf(TEXT("조종 %s (H)   %s   출격 %d회   최근 %d대   대기 %d회"),
					Ship->bAutoHelm ? TEXT("자동") : TEXT("수동"), Ship->bRecall ? TEXT("귀환") : Ship->bAutoLaunch ? TEXT("자동 발진") : TEXT("수동 발진"),
					Link.sorties, Battle.hierarchy->lastCount, Link.holds)
				: FString::Printf(TEXT("모함 %s   출격 결정 %d회   대기 %d회"), Status, Link.sorties, Link.holds);
			Label(Dispatch, Left, Y, 14, Bright);
			Y += 23 * Scale;
			Label(FString::Printf(TEXT("교신 %s   수신 %d   손실 %d   선택 변화 %d/%d"), Link.silent ? TEXT("차단") : TEXT("연결"),
				Link.deliveries, Link.dropped, Link.changed, Link.decisions), Left, Y, 14, Dim);
			Y += 27 * Scale;
			if (Battle.hierarchy)
			{
				const auto& Costs = Battle.safety.costs;
				const auto Rates = Costs.rates({});
				Label(FString::Printf(TEXT("%s   근접 %.1f%%   불안정 %.1f%%   개입량 %.1f%%"),
					Battle.safety.rigid ? TEXT("6DOF") : TEXT("기본"), 100.*Rates[0],100.*Rates[1],100.*Rates[2]),
					Left,Y,14,Dim);
				Y += 24 * Scale;
				Label(FString::Printf(TEXT("경로 보정 %d   안전 경로 없음 %d   예측 오류 %d"),
					Costs.corrections, Costs.infeasible, Costs.invalidPath), Left,Y,14,Dim);
				Y += 22 * Scale;
				Label(FString::Printf(TEXT("예측 위험   기체 간격 %d   최저 고도 %d   모함 %d"),
					Costs.peerRisk, Costs.floorRisk, Costs.shipRisk), Left,Y,14,Dim);
				Y += 22 * Scale;
				Label(FString::Printf(TEXT("사격 보류   기체 상태 %d   아군 %d   모함 %d"),
					Costs.heldState, Costs.heldPeer, Costs.heldShip), Left,Y,14,Dim);
				Y += 24 * Scale;
			}
		}
		const int32 Top = int32(std::max_element(std::begin(Mean), std::end(Mean)) - std::begin(Mean));
		if (Battle.hierarchy && !bDebugPanel)
		{
			// Showcase mode: show only top 3 active policy rows to keep TWS radar clear.
			int32 Order[flight::Moves];
			for (int32 I = 0; I < flight::Moves; ++I) { Order[I] = I; }
			std::sort(std::begin(Order), std::end(Order), [&](int32 A, int32 B) { return Mean[A] > Mean[B]; });
			const float GraphHeight = 20.f * Scale;
			int32 Shown = 0;
			for (int32 K = 0; K < flight::Moves && Shown < 3; ++K)
			{
				const int32 I = Order[K];
				if (Shown > 0 && Mean[I] < 0.005f) { continue; }
				const FLinearColor Color = I == Top && Opinions.Num() ? Bright : Dim;
				Trace(Odds[I], Plot, Y, Width, GraphHeight, 0, 0.8f, Color);
				Label(MoveNames[I], Left, Y + GraphHeight * .5f, 14, Color);
				Label(Opinions.Num() ? FString::Printf(TEXT("%.0f%%"), Mean[I] * 100) : TEXT("-"), Value, Y + GraphHeight * .5f, 14, Color);
				Y += GraphHeight + 8 * Scale;
				++Shown;
			}
			Y += 12 * Scale;
		}
		else
		{
			// Leave the event history above the radar when the fleet counters are visible.
			const float GraphHeight = (Battle.hierarchy ? 25.f : Team.link.enabled ? 38.f : 44.f) * Scale;
			for (int32 I = 0; I < flight::Moves; ++I)
			{
				const FLinearColor Color = I == Top && Opinions.Num() ? Bright : Dim;
				Trace(Odds[I], Plot, Y, Width, GraphHeight, 0, 0.8f, Color);
				Label(MoveNames[I], Left, Y + GraphHeight * .5f, 14, Color);
				Label(Opinions.Num() ? FString::Printf(TEXT("%.0f%%"), Mean[I] * 100) : TEXT("-"), Value, Y + GraphHeight * .5f, 14, Color);
				Y += GraphHeight + 10 * Scale;
			}
			Y += 18 * Scale;
		}
	}
	else
	{
		Label(TEXT("전술 규칙   신경망 꺼짐"), Left, Y, 18, Bright);
		Y += 46 * Scale;
	}

	float Reach = 0.2f;
	for (const float V : Score) { Reach = FMath::Max(Reach, FMath::Abs(V) * 1.1f); }
	Label(TEXT("전투 보상"), Left, Y, 14, Bright);
	Label(FString::Printf(TEXT("%+.2f"), Gain), Value, Y, 14, Gain < 0 ? Red : Bright);
	Y += 26 * Scale;
	Trace(Score, Left, Y, Plot + Width - Left, 72 * Scale, -Reach, Reach, Bright);
	Label(TEXT("0"), Value, Y + 26 * Scale, 14, Dim);
	Y += 74 * Scale;
	Label(FString::Printf(TEXT("%.0f초 전"), (Samples - 1) * SamplePeriod), Left, Y, 12, Dim);
	Label(TEXT("지금"), Plot + Width - 28 * Scale, Y, 12, Dim);
	Y += 34 * Scale;
	Label(FString::Printf(TEXT("%s격추 %d   손실 %d   적 드론 %d"), Ship->Rival || Ship->bInterceptLab ? TEXT("") : *FString::Printf(TEXT("웨이브 %d   "), Ship->Wave), Battle.kills, Lost, Foes), Left, Y, 14, Dim);
	Y += 42 * Scale;
	if (bDebugPanel || !Battle.hierarchy)
	{
		for (int32 I = 0; I < Changes.Num(); ++I)
		{
			Label(Changes[I], Left, Y, 14, FLinearColor(Bright.R, Bright.G, Bright.B, 1 - 0.25f * I));
			Y += 24 * Scale;
		}
	}
	else
	{
		Label(TEXT("F5 디버그 로그 표시"), Left, Y, 11, FLinearColor(Dim.R, Dim.G, Dim.B, 0.65f));
	}
}

void ASkyHUD::Stores(const ACarrier* Ship, int32 Friends)
{
	const float Scale = Canvas->ClipY / 1080, Half = 236 * Scale;
	const FVector2D Nose(Canvas->ClipX - 40 * Scale - Half, Canvas->ClipY - 218 * Scale);
	// Drawn wider at the bays than it is, or forty of them would not fit. Share of the half span here, and on the ship.
	const float Drawn[] = { 0, 0.12f, 0.49f, 0.54f, 0.93f, 1 }, Real[] = { 0, 0.139f, 0.277f, 0.373f, 0.516f, 1 };
	const auto SectionOf = [&](float U)
	{
		int32 I = 1;
		while (I < 5 && FMath::Abs(U) > Drawn[I]) { ++I; }
		return ACarrier::SectionAt(FMath::Sign(U) * FMath::GetMappedRangeValueClamped(FVector2f(Drawn[I - 1], Drawn[I]), FVector2f(Real[I - 1], Real[I]), FMath::Abs(U)) * 54950);
	};
	const auto At = [&](float U, float Chord) // 0 at the leading edge, 1 at the trailing one
	{
		const float A = FMath::Abs(U);
		return Nose + FVector2D(U * Half, (88 * FMath::Pow(A, 1.3f) + (62 - 36 * A) * Chord) * Scale);
	};
	constexpr int32 Pieces = 48;
	for (int32 I = 0; I < Pieces; ++I)
	{
		const float From = 2.f * I / Pieces - 1, To = 2.f * (I + 1) / Pieces - 1;
		const bool bTorn = Ship->IsTorn(SectionOf((From + To) / 2));
		for (const float Chord : { 0.f, 1.f }) { Stroke(At(From, Chord), At(To, Chord), bTorn ? Red : Bright, bTorn ? 1 : 2); }
	}
	for (const float U : { -1.f, 1.f }) { Stroke(At(U, 0), At(U, 1), Ship->IsTorn(SectionOf(U)) ? Red : Bright, 2); }

	// The bays in the order the ship empties them: full, its drone out flying, its drone lost.
	int32 Aboard[2] = {};
	for (int32 I = 0; I < ACarrier::MaxStock; ++I)
	{
		const FVector Bay = ACarrier::BaySlot(I).GetLocation();
		const int32 Cell = I / 4 % 20;
		const float U = (I % 2 ? 1 : -1) * (I / 2 % 2 ? 0.555f + Cell % 10 * 0.039f : 0.135f + Cell % 10 * 0.037f);
		const FVector2D P = At(U, Cell / 10 ? 0.7f : 0.3f);
		const float W = 5.5f * Scale, L = 9 * Scale;
		if (Ship->IsTorn(ACarrier::SectionAt(Bay.Y)))
		{
			Stroke(P - FVector2D(W, L) / 2, P + FVector2D(W, L) / 2, Red, 1);
		}
		else if (I < Ship->Stock)
		{
			++Aboard[I % 2];
			DrawRect(Bright, P.X - W / 2, P.Y - L / 2, W, L);
		}
		else if (I < Ship->Stock + Friends)
		{
			DrawRect(FLinearColor(Bright.R, Bright.G, Bright.B, 0.3f), P.X - W / 2, P.Y - L / 2, W, L);
		}
		else { DrawRect(Red, P.X - W / 2, P.Y - Scale, W, 2 * Scale); }
	}
	const float Hubs[] = { -480.5f, -332, -184.5f, -47.25f, 47.25f, 184.5f, 332, 480.5f }, Shown[] = { -0.93f, -0.62f, -0.34f, -0.07f, 0.07f, 0.34f, 0.62f, 0.93f };
	for (int32 I = 0; I < flight::FlightModel::Engines; ++I)
	{
		const FVector2D P = At(Shown[I], 1) + FVector2D(0, 7 * Scale);
		const float R = 5 * Scale;
		if (Ship->Flight->engineRunning[I] && !Ship->IsTorn(ACarrier::SectionAt(Hubs[I] * 100))) { Stroke(P - FVector2D(R, 0), P + FVector2D(R, 0), Bright, 3); continue; }
		Stroke(P - FVector2D(R, R), P + FVector2D(R, R), Red, 2);
		Stroke(P - FVector2D(R, -R), P + FVector2D(R, -R), Red, 2);
	}
	const float Under = Nose.Y + 132 * Scale;
	Readout(FString::Printf(TEXT("L %02d"), Aboard[0]), Nose.X - Half, Under, 17, Bright);
	Readout(FString::Printf(TEXT("R %02d"), Aboard[1]), Nose.X + Half, Under, 17, Bright, true);
	const float Hull = Ship->Defense.Hull;
	Readout(TEXT("HULL"), Nose.X - 134 * Scale, Under, 17, Hull > 35 ? Bright : Red);
	Bar(Nose.X - 66 * Scale, Under + 9 * Scale, 196 * Scale, Hull / 100, Hull > 35 ? Bright : Red);

	int32 Rockets = 0, Low = 0;
	double Fuel = 0;
	for (TActorIterator<ADrone> It(GetWorld()); It; ++It)
	{
		const flight::Drone* Drone = It->bHostile || !It->IsAlive() ? nullptr : Ship->Battle->drone(It->GetId());
		if (!Drone) { continue; }
		Rockets += Drone->missiles + Drone->interceptors;
		Low += Drone->low;
		Fuel += Drone->fuel / Friends;
	}
	const TTuple<const TCHAR*, FString, bool> Rows[] = {
		{ TEXT("DRONE"), FString::FromInt(Ship->Stock), Ship->Stock == 0 },
		{ Ship->bRecall ? TEXT("RTB") : TEXT("AIR"), FString::FromInt(Friends), false },
		{ TEXT("LOST"), FString::FromInt(FMath::Max(0, ACarrier::MaxStock - Ship->Stock - Friends)), false },
		{ TEXT("AAM"), Friends ? FString::FromInt(Rockets) : TEXT("---"), false },
		{ TEXT("FUEL"), Friends ? FString::Printf(TEXT("%.0f%%"), Fuel * 100) : TEXT("---"), Low > 0 },
		{ TEXT("DMG"), FString::Printf(TEXT("%.0f%%"), 100 - Hull), Hull <= 35 },
	};
	float Y = Nose.Y - 176 * Scale;
	for (const auto& [Name, Value, bBad] : Rows)
	{
		Readout(Name, Nose.X + 40 * Scale, Y, 20, bBad ? Red : Bright);
		Readout(Value, Nose.X + Half, Y, 20, bBad ? Red : Bright, true);
		Y += 27 * Scale;
	}
}

void ASkyHUD::Sights(const ACarrier* Ship)
{
	const float Scale = Canvas->ClipY / 1080, Middle = Canvas->ClipX / 2, Y = Canvas->ClipY * 0.46f;
	const float W = 104 * Scale, H = 30 * Scale, Tip = 14 * Scale;
	const auto Tag = [&](const TCHAR* Name, double Value, float Side) // a box that points at the middle
	{
		const float Out = Middle + Side * 390 * Scale, In = Out - Side * W;
		const FVector2D Corners[] = { { Out, Y }, { In, Y }, { In - Side * Tip, Y + H / 2 }, { In, Y + H }, { Out, Y + H }, { Out, Y } };
		for (int32 I = 0; I < 5; ++I) { Stroke(Corners[I], Corners[I + 1], Bright, 1.5f); }
		Readout(Name, FMath::Min(Out, In), Y - 25 * Scale, 16, Bright);
		Readout(FString::Printf(TEXT("%.0f"), Value), FMath::Max(Out, In) - 8 * Scale, Y + 2 * Scale, 19, Bright, true);
	};
	Tag(TEXT("SPEED"), Ship->Velocity.Size() * 0.036, -1);
	Tag(TEXT("ALT"), Ship->GetActorLocation().Z / 100, 1);
	// Where the ship is going.
	const FVector Way = Project(Ship->GetActorLocation() + Ship->Velocity.GetSafeNormal() * 2e6);
	if (Way.Z > 0 && Way.X > 540 * Scale)
	{
		const FVector2D P(Way.X, Way.Y);
		const float R = 6 * Scale;
		for (int32 I = 0; I < 12; ++I)
		{
			const auto Rim = [&](int32 K) { return P + FVector2D(FMath::Cos(K * UE_TWO_PI / 12), FMath::Sin(K * UE_TWO_PI / 12)) * R; };
			Stroke(Rim(I), Rim(I + 1), Bright, 1.5f);
		}
		for (const float Side : { -1.f, 1.f }) { Stroke(P + FVector2D(Side * R, 0), P + FVector2D(Side * 3 * R, 0), Bright, 1.5f); }
	}
	const FVector Eye = PlayerOwner->PlayerCameraManager->GetCameraLocation();
	for (TActorIterator<ADrone> It(GetWorld()); It; ++It)
	{
		if (!It->IsAlive() || (It->bHostile && !Ship->Battle->radar.tracks.count(It->GetId()))) { continue; } // what the radar has not found is not shown
		const FVector Screen = Project(It->GetActorLocation());
		const double Range = FVector::Dist(It->GetActorLocation(), Eye) / 100;
		if (Screen.Z <= 0 || Screen.X < 0 || Screen.X > Canvas->ClipX || Screen.Y < 0 || Screen.Y > Canvas->ClipY) { continue; }
		const float R = FMath::Clamp(9000 / Range, 5., 14.) * Scale;
		const FLinearColor& Color = It->bHostile ? Red : Ally;
		const FVector2D P(Screen.X, Screen.Y);
		for (int32 I = 0; I < 4; ++I)
		{
			const auto Corner = [&](int32 K) { return P + FVector2D(K % 4 == 0 || K % 4 == 3 ? -R : R, K % 4 < 2 ? -R : R); };
			Stroke(Corner(I), Corner(I + 1), Color, It->bHostile ? 1.5f : 1);
		}
	}
	if (Ship->Defense.Hull > 0 && FMath::RadiansToDegrees(Ship->Flight->alpha()) > 10.5) { Label(TEXT("▲ 실속 주의"), Middle, Canvas->ClipY * 0.64f, 18, Red, true); }
}

void ASkyHUD::DrawHUD()
{
	Super::DrawHUD();
	if (const auto* Lab = Cast<AFormationPawn>(GetOwningPawn()))
	{
		const float S = Canvas->ClipY / 1080;
		const auto& C = Lab->Course;
		const FLinearColor Mint(.12f,1,.78f), Amber(1,.65f,.12f), White = FLinearColor::White;
		if (Lab->bTeam)
		{
			const auto& M=Lab->Team;
			const TCHAR* Names[] = {TEXT("분산 배정"),TEXT("배정 고정"),TEXT("메시지 차단")};
			const TCHAR* Phase = Lab->Finished() ? (M.success(C) ? TEXT("임무 완료") : TEXT("미통과")) :
				M.leg==3 ? TEXT("복귀 비행") : M.blackout(C.tick) ? TEXT("통신 단절") :
				M.leg==1 ? TEXT("센서 고장 후 측량") : TEXT("구역 측량");
			DrawRect(FLinearColor(.005f,.025f,.06f,.88f),30*S,30*S,620*S,207*S);
			Label(FString::Printf(TEXT("SURVEY TEAM   /   %s   ·   %s   #%u"),Names[Lab->ProtocolIndex],Lab->bStress ? TEXT("확장") : TEXT("기본"),Lab->Seed),50*S,42*S,18,Mint);
			Label(FString::Printf(TEXT("%s   %.1f / 124 s%s"),Phase,C.time(),Lab->bFrozen ? TEXT(" Ⅱ") : TEXT("")),50*S,74*S,24,White);
			Label(FString::Printf(TEXT("관측 %d / 90     중복 %d     복귀 %d / 4"),M.observed,M.duplicates,M.returned),50*S,120*S,18,White);
			Label(FString::Printf(TEXT("최소 전진 속도 %.1f m/s     최소 간격 %.1f m"),C.tick ? Lab->Motion.minForward : 0.,C.tick ? C.stats.gap : 0.),50*S,151*S,17,Lab->Motion.reversing ? Amber : White);
			const FString Event=M.failed<0 ? TEXT("카메라 4대 정상") : FString::Printf(TEXT("%c 카메라 고장    ·    인수 기체 %c"),'A'+M.failed,M.replacement<0 ? '-' : 'A'+M.replacement);
			Label(Event,50*S,183*S,17,M.failed<0 ? Mint : Amber);
			DrawRect(Mint,30*S,234*S,float(620*C.tick)/formation::team::Finish*S,3*S);
		}
		else if (Lab->bChoice)
		{
			const auto& X = Lab->Survey;
			const auto& Z = X.zones[X.leg];
			const TCHAR* Names[] = {TEXT("A 규칙"),TEXT("B 무작위 초기화"),TEXT("C 모방 후 강화학습")};
			const TCHAR* Shapes[] = {TEXT("V자"),TEXT("일렬"),TEXT("횡렬")};
			const TCHAR* Phase = Lab->Finished() ? (X.pass(C) ? TEXT("통과") : TEXT("미통과")) :
				X.requests<=X.leg ? TEXT("응답 대기") : C.tick-X.changedAt < formation::survey::Transition ? TEXT("자리 이동") :
				C.tick-X.leg*formation::survey::Leg > 10*formation::Hz ? TEXT("측정 중") : TEXT("대형 유지");
			DrawRect(FLinearColor(.005f,.025f,.06f,.86f),30*S,30*S,625*S,202*S);
			Label(FString::Printf(TEXT("SURVEY   /   %s   ·   %s   #%u"),Names[Lab->Selector],Lab->bStress ? TEXT("확장") : TEXT("기본"),Lab->Seed),50*S,43*S,18,Mint);
			Label(FString::Printf(TEXT("%d구간   %s   ·   %s     %.1f / 39 s%s"),X.leg+1,Shapes[X.shape],Phase,C.time(),Lab->bFrozen ? TEXT(" Ⅱ") : TEXT("")),50*S,78*S,23,White);
			Label(FString::Printf(TEXT("비행 구역 폭 %.0f m    목표 관측 폭 %.0f m"),Z.width,Z.span),50*S,122*S,17,White);
			Label(FString::Printf(TEXT("대형 오차 %.1f m    최소 간격 %.1f m"),C.error,C.tick ? C.stats.gap : 0.),50*S,151*S,17,White);
			Label(FString::Printf(TEXT("통과 구간 %d / 3    최대 경계 초과 %.1f m"),X.valid,X.worst),50*S,181*S,17,X.worst>0 ? Amber : Mint);
			DrawRect(Mint,30*S,229*S,float(625*C.tick)/formation::survey::Finish*S,3*S);
		}
		else
		{
			const TCHAR* Modes[] = {TEXT("협동"), TEXT("단독 관측"), TEXT("경고 공유 차단"), TEXT("주변 입력 차단"),
				TEXT("새 정책 · 단절"),TEXT("기존 · 단절"),TEXT("새 정책 · 정상"),TEXT("새 정책 · 경고 차단"),TEXT("새 정책 · 전체 차단")};
			const auto Mode = Lab->ObservationMode();
			const TCHAR* Phase = C.done() ? (C.stats.passed(Mode) ? TEXT("통과") : TEXT("실패")) :
				C.tick >= formation::Exit ? (C.stats.reformed ? TEXT("3대 재편성 완료") : TEXT("1대 이탈 · 재편성")) :
				C.time() < 4 ? TEXT("V 대형 합류") : C.time() < 17 ? TEXT("첫 장애물") : C.time() < 26 ? TEXT("선회") : TEXT("두 번째 장애물");
			DrawRect(FLinearColor(.005f,.025f,.06f,.84f),30*S,30*S,655*S,168*S);
			Label(FString::Printf(TEXT("FORMATION    /    %s    ·    %s   #%u"),Modes[Lab->ModeIndex],Lab->bStress ? TEXT("확장") : TEXT("기본"),Lab->Seed),50*S,43*S,18,Mint);
			Label(FString::Printf(TEXT("%s    %.1f / 58 s %s"),Phase,C.time(),Lab->bFrozen ? TEXT(" Ⅱ") : TEXT("")),50*S,78*S,25,White);
			Label(FString::Printf(TEXT("대형 오차 %.1f m    최소 간격 %.1f m"),C.error,C.tick ? C.stats.gap : 0.),50*S,122*S,17,White);
			Label(FString::Printf(TEXT("장애물 최소 여유 %.1f m"),C.tick ? C.stats.clear : 0.),50*S,151*S,17,C.stats.clear < 0 ? Amber : White);
			DrawRect(Mint,30*S,196*S,float(655*C.time()/58)*S,3*S);
			if (Mode == formation::Mode::Outage)
			{
				const FString Link = C.offline() ? FString::Printf(TEXT("통신 단절  ·  %.1f초 후 복구"),(C.onlineAt-C.tick)*formation::Dt) :
					C.tick < C.onlineAt ? FString::Printf(TEXT("통신 정상  ·  %.1f초에 단절"),C.offlineAt*formation::Dt) :
					C.stats.rejoined ? FString::Printf(TEXT("통신 복구  ·  %.2f초 만에 재합류"),C.stats.rejoin) :
					C.tick >= formation::Exit ? TEXT("통신 복구  ·  재합류 실패") : TEXT("통신 복구  ·  재합류 중");
				DrawRect(FLinearColor(.005f,.025f,.06f,.84f),30*S,200*S,655*S,44*S);
				Label(Link,50*S,208*S,18,C.offline() ? Amber : Mint);
			}
		}
		for (int32 I=0; I<formation::Count; ++I)
		{
			const auto& Plane = C.craft[I];
			if (!Plane.active) { continue; }
			const auto V = Project(Lab->WorldPoint(Plane.pos));
			const auto T = Project(Lab->WorldPoint(Plane.slot));
			const FLinearColor Ink = Plane.signal ? Amber : Mint;
			DrawLine(V.X,V.Y,T.X,T.Y,FLinearColor(1,1,1,.4f),1);
			DrawLine(T.X-7*S,T.Y,T.X+7*S,T.Y,White,1.5f);
			DrawLine(T.X,T.Y-7*S,T.X,T.Y+7*S,White,1.5f);
			if (Lab->bTeam)
			{
				const auto& A=Lab->Team.agents[I];
				const TCHAR* Roles[]={TEXT("대기"),TEXT("좌측"),TEXT("중앙"),TEXT("우측")};
				const auto RoleLabel=Lab->Team.leg==3 ? TEXT("복귀") : !A.camera ? TEXT("고장") : Roles[A.role+1];
				Label(FString::Printf(TEXT("%c  %s  %.0f%%"),'A'+I,RoleLabel,100*A.battery),V.X,V.Y-44*S,17,A.camera ? Mint : Amber,true);
			}
			else { Label(FString::Printf(TEXT("%c"),'A'+I),V.X,V.Y-43*S,18,Ink,true); }
		}
		DrawRect(FLinearColor(.005f,.025f,.06f,.8f),0,Canvas->ClipY-56*S,Canvas->ClipX,56*S);
		const TCHAR* Keys = Lab->bTeam ? TEXT("1 분산 배정    2 배정 고정    3 메시지 차단") :
			Lab->bChoice ? TEXT("1 규칙    2 무작위 초기화    3 모방 후 강화학습") :
			TEXT("1~4 기존 정책    5 새 정책 단절    6 기존 단절    7 정상    8 경고 차단    9 전체 차단");
		Label(FString(Keys)+TEXT("    |    Space 정지    R 재시작    N 다음    H 난이도"),Canvas->ClipX/2,Canvas->ClipY-41*S,17,White,true);
		return;
	}
	const ACarrier* Ship = Cast<ACarrier>(GetOwningPawn());
	if (!Ship)
	{
		return;
	}
	const float Scale = Canvas->ClipY / 1080, Now = GetWorld()->GetTimeSeconds();
	if (PlayerOwner->WasInputKeyJustPressed(EKeys::F1)) { HelpUntil = Now < HelpUntil ? Now : Now + 20; }
	if (PlayerOwner->WasInputKeyJustPressed(EKeys::F5)) { bDebugPanel = !bDebugPanel; }
	int32 Friends = 0, Foes = 0, Strength[ACarrier::Wings] = {}, Fighting[ACarrier::Wings] = {};
	const ADrone* Leader[ACarrier::Wings] = {};
	const FVector Eye = PlayerOwner->PlayerCameraManager->GetCameraLocation();
	double Nearest = TNumericLimits<double>::Max(); // hostile, m
	for (TActorIterator<ADrone> It(GetWorld()); It; ++It)
	{
		if (!It->IsAlive() || (It->bHostile && !Ship->Battle->radar.tracks.count(It->GetId())))
		{
			continue; // what the radar has not found is not shown
		}
		++(It->bHostile ? Foes : Friends);
		if (!It->bHostile)
		{
			const int32 Wing = It->GetWing();
			++Strength[Wing];
			Fighting[Wing] += It->GetRole() != flight::Role::Form && It->GetRole() != flight::Role::Retire;
			if (!Leader[Wing] || It->GetId() < Leader[Wing]->GetId()) { Leader[Wing] = *It; }
			continue;
		}
		Nearest = FMath::Min(Nearest, FVector::Dist(It->GetActorLocation(), Ship->GetActorLocation()) / 100);
	}

	Sights(Ship);
	Mind(Ship, Friends, Foes);

	TArray<FVector2D> Placed; // marks so far. One that would cover another is left out
	const auto OnPanel = [&](const FVector2D& At) // or the instruments
	{
		const float FromRight = Canvas->ClipX - At.X, FromBottom = Canvas->ClipY - At.Y;
		return At.X < 540 * Scale || (FromRight < 320 * Scale && At.Y < 330 * Scale) || (FromRight < 540 * Scale && FromBottom < 410 * Scale);
	};
	// The enemy's ship carries its own mark. Out of view it is on the scope, with the same facts at the right edge.
	const float Middle = Canvas->ClipX / 2;
	float Top = 40 * Scale;
	if (const ACarrier* Rival = Ship->Rival; Rival && Rival->Defense.Hull > 0)
	{
		const FVector Screen = Project(Rival->GetActorLocation());
		const float W = 60 * Scale, H = 26 * Scale, L = 12 * Scale;
		const bool bSeen = Screen.Z > 0 && Screen.X > W && Screen.X < Canvas->ClipX - W && Screen.Y > 3 * H && Screen.Y < Canvas->ClipY - 3 * H;
		const FVector2D At = bSeen ? FVector2D(Screen.X, Screen.Y) : FVector2D(Canvas->ClipX - 160 * Scale, Canvas->ClipY * 0.46f);
		Placed.Add(At - FVector2D(0, H + 16 * Scale));
		Label(FString::Printf(TEXT("적 항모   %.1f km"), FVector::Dist(Rival->GetActorLocation(), Ship->GetActorLocation()) / 100000), At.X, At.Y - H - 28 * Scale, 16, Red, true);
		Bar(At.X - W, At.Y + (bSeen ? H + 8 * Scale : -H), 2 * W, Rival->Defense.Hull / 100, Red);
		for (const float X : { -1.f, 1.f })
		{
			for (const float Y : { -1.f, 1.f })
			{
				if (!bSeen) { continue; }
				DrawLine(At.X + X * W, At.Y + Y * H, At.X + X * (W - L), At.Y + Y * H, Red, 1.5f * Scale);
				DrawLine(At.X + X * W, At.Y + Y * H, At.X + X * W, At.Y + Y * (H - L), Red, 1.5f * Scale);
			}
		}
	}
	// One tag per wing on its leader, the selected one first.
	for (int32 Turn = -1; Turn < ACarrier::Wings; ++Turn)
	{
		const int32 Wing = Turn < 0 ? Ship->Selected : Turn;
		if (Wing < 0 || !Leader[Wing] || (Turn >= 0 && Wing == Ship->Selected)) { continue; }
		const FVector Screen = Project(Leader[Wing]->GetActorLocation());
		const FVector2D At(Screen.X, Screen.Y - 26 * Scale);
		if (Screen.Z <= 0 || OnPanel(At) || Placed.ContainsByPredicate([&](const FVector2D& Other) { return FVector2D::Distance(At, Other) < 30 * Scale; })) { continue; }
		Placed.Add(At);
		const bool bPicked = Turn < 0;
		DrawRect(bPicked ? Bright : Plate, At.X - 12 * Scale, At.Y - 12 * Scale, 24 * Scale, 24 * Scale);
		DrawLine(At.X, At.Y + 12 * Scale, Screen.X, Screen.Y - 5 * Scale, Dim);
		Label(FString::FromInt((Wing + 1) % 10), At.X, At.Y - 12 * Scale, 14, bPicked ? FLinearColor::Black : Bright, true);
	}
	// Where each own drone plans to be over the next two seconds, amber while that makes way for somebody.
	for (TActorIterator<ADrone> It(GetWorld()); It; ++It)
	{
		const flight::Drone* Drone = It->bHostile || !It->IsAlive() ? nullptr : Ship->Battle->drone(It->GetId());
		if (!Drone || Drone->planned < 0 || FVector::Dist(It->GetActorLocation(), Eye) > 4e5) { continue; }
		const bool bYields = Drone->swerve > 0 || Drone->pace < 1;
		const float Size = (bYields ? 5 : 3) * Scale;
		for (int32 K = 3; K <= flight::Drone::Ahead; ++K) // the first steps may have been flown already
		{
			const FVector Dot = Project(Centimetres(Drone->path[K]));
			if (Dot.Z > 0 && !OnPanel(FVector2D(Dot.X, Dot.Y))) { DrawRect(bYields ? FLinearColor(1, 0.45f, 0.02f, 0.95f) : FLinearColor(Ally.R, Ally.G, Ally.B, 0.4f), Dot.X - Size / 2, Dot.Y - Size / 2, Size, Size); }
		}
	}
	// What each drone in a fight has made up its mind to do, and how sure it is.
	for (TActorIterator<ADrone> It(GetWorld()); It; ++It)
	{
		const FOpinion* Opinion = It->bHostile ? nullptr : Opinions.Find(It->GetId());
		const FVector Screen = Opinion && It->IsAlive() ? Project(It->GetActorLocation()) : FVector::ZeroVector;
		const FVector2D At(Screen.X, Screen.Y + 10 * Scale);
		if (Screen.Z <= 0 || OnPanel(At) || Placed.ContainsByPredicate([&](const FVector2D& Other) { return FMath::Abs(At.X - Other.X) < 84 * Scale && FMath::Abs(At.Y - Other.Y) < 24 * Scale; })) { continue; }
		Placed.Add(At);
		Label(FString::Printf(TEXT("%s%s %.0f%%"), MoveNames[Opinion->Thought.move], PaceNames[Opinion->Thought.pace], Opinion->Thought.odds[Opinion->Thought.move] * 100), At.X, At.Y, 14, Bright, true);
	}
	// Fuel over every own drone near enough to tell apart, red once it has to go home.
	for (TActorIterator<ADrone> It(GetWorld()); It; ++It)
	{
		const flight::Drone* Drone = It->bHostile || !It->IsAlive() ? nullptr : Ship->Battle->drone(It->GetId());
		if (!Drone || Drone->age < 3 || FVector::Dist(It->GetActorLocation(), Eye) > 3e5) { continue; }
		const FVector Screen = Project(It->GetActorLocation());
		const float Wide = 34 * Scale, High = 4 * Scale;
		const FVector2D At(Screen.X - Wide / 2, Screen.Y - 20 * Scale);
		if (Screen.Z <= 0 || OnPanel(At)) { continue; }
		DrawRect(FLinearColor(0, 0, 0, 0.55f), At.X - Scale, At.Y - Scale, Wide + 2 * Scale, High + 2 * Scale);
		DrawRect(Drone->low ? Red : Bright, At.X, At.Y, Wide * float(Drone->fuel), High);
	}
	// One mark per enemy group: how many, how far. The biggest first, and only where there is room.
	TArray<flight::Threat> Groups(Ship->Battle->commander.threats.data(), Ship->Battle->commander.threats.size());
	Groups.Sort([](const flight::Threat& A, const flight::Threat& B) { return A.contacts.size() > B.contacts.size(); });
	for (const flight::Threat& Threat : Groups)
	{
		const FVector Screen = Project(Centimetres(Threat.at));
		const float Y = Screen.Y - 22 * Scale, R = 7 * Scale;
		const FVector2D At(Screen.X, Y - 24 * Scale);
		if (Screen.Z <= 0 || OnPanel(At) || Placed.ContainsByPredicate([&](const FVector2D& Other) { return FMath::Abs(At.X - Other.X) < 130 * Scale && FMath::Abs(At.Y - Other.Y) < 44 * Scale; })) { continue; }
		Placed.Add(At);
		DrawLine(Screen.X - R, Y - R, Screen.X + R, Y - R, Red, 2 * Scale);
		DrawLine(Screen.X - R, Y - R, Screen.X, Y, Red, 2 * Scale);
		DrawLine(Screen.X + R, Y - R, Screen.X, Y, Red, 2 * Scale);
		Label(FString::Printf(TEXT("%d대  %.1f km"), int32(Threat.contacts.size()), Threat.range / 1000), Screen.X, Y - 36 * Scale, 14, Bright, true);
	}
	int32 Missiles = 0;
	for (TActorIterator<AMissile> It(GetWorld()); It; ++It)
	{
		const flight::Missile* Missile = It->IsLive() ? Ship->Battle->missile(It->GetId()) : nullptr;
		if (!Missile || !Missile->hostile) { continue; }
		++Missiles;
		const FVector Screen = Project(It->GetActorLocation());
		if (Screen.Z > 0)
		{
			DrawLine(Screen.X - 6 * Scale, Screen.Y - 14 * Scale, Screen.X, Screen.Y - 7 * Scale, Red, 2 * Scale);
			DrawLine(Screen.X + 6 * Scale, Screen.Y - 14 * Scale, Screen.X, Screen.Y - 7 * Scale, Red, 2 * Scale);
		}
	}

	const auto Notice = [&](const FString& Text, const FLinearColor& Color)
	{
		Label(Text, Middle, Top, 20, Color, true);
		Top += 34 * Scale;
	};
	if (Missiles) { Notice(FString::Printf(TEXT("▲ 미사일 %d발 접근"), Missiles), Red); }
	else if (Foes && Nearest > flight::Tactics::CommitRange + flight::Tactics::Forward) { Notice(FString::Printf(TEXT("적 드론 %d대   %.1f km"), Foes, Nearest / 1000), Red); }
	if (Ship->bInterceptLab)
	{
		int32 Rounds = 0;
		for (TActorIterator<ADrone> It(GetWorld()); It; ++It)
		{
			const flight::Drone* Drone = Ship->Battle->drone(It->GetId());
			if (Drone && !Drone->hostile) { Rounds += Drone->interceptors; }
		}
		const TCHAR* Defenses[] = { TEXT("몸으로 막기"), TEXT("각자 요격"), TEXT("공유 요격") };
		const flight::Battle& Battle = *Ship->Battle;
		Notice(FString::Printf(TEXT("%s   남은 요격탄 %d"), Defenses[int32(Battle.missileDefense)], Rounds), Bright);
		Notice(FString::Printf(TEXT("발사 %d   격추 %d   겹친 발사 %d"), Battle.shots, Battle.downed, Battle.doubled), Bright);
	}

	Stores(Ship, Friends);

	// Top right: what every wing is doing. The number is the key that selects it.
	const float Right = Canvas->ClipX - 40 * Scale - 236 * Scale;
	for (int32 I = 0, Row = 0; I < ACarrier::Wings; ++I)
	{
		if (!Strength[I]) { continue; }
		const flight::Mission Mission = Ship->Battle->commander.assigned(I);
		const TCHAR* Doing = Mission == flight::Mission::Return ? TEXT("귀환") : Mission == flight::Mission::Escort ? TEXT("호위")
			: Mission == flight::Mission::Defense ? TEXT("미사일 방어") : Mission == flight::Mission::Reserve ? TEXT("예비")
			: Mission == flight::Mission::Intercept ? TEXT("요격") : Mission == flight::Mission::Strike ? TEXT("항모 공격") : Fighting[I] ? TEXT("교전") : TEXT("대기");
		const float At = (43 + 27 * Row++) * Scale;
		const bool bPicked = Ship->Selected == I;
		const FLinearColor Color = bPicked ? FLinearColor::Black : Fighting[I] || Mission != flight::Mission::Auto ? Bright : Dim;
		if (bPicked) { DrawRect(Bright, Right, At, 236 * Scale, 27 * Scale); }
		Label(FString::FromInt((I + 1) % 10), Right + 26 * Scale, At + 1 * Scale, 14, Color, true);
		Label(FString::Printf(TEXT("%d대"), Strength[I]), Right + 60 * Scale, At + 1 * Scale, 14, Color);
		Label(Doing, Right + 118 * Scale, At + 1 * Scale, 14, Color);
	}

	Scope(Ship, 200 * Scale, Canvas->ClipY - 186 * Scale, 142 * Scale);

	// The keys: at the start, then only when asked for.
	const float Bottom = Canvas->ClipY - 60 * Scale;
	if (Now < HelpUntil)
	{
		DrawRect(Plate, Middle - 440 * Scale, Bottom - 100 * Scale, 880 * Scale, 100 * Scale);
		Label(TEXT("W/S 출력    A/D 선회    Q/E 하강·상승    마우스 시점    휠 거리"), Middle, Bottom - 92 * Scale, 14, Bright, true);
		const TCHAR* LaunchHint = Ship->bAutoLaunch ? (Ship->bRecall ? TEXT("자동 출격 중지   R 재개") : TEXT("자동 출격   Space 추가 출격   R 귀환")) : TEXT("Space 드론 출격    R 귀환");
		Label(FString::Printf(TEXT("%s    %s    F1 닫기"), LaunchHint, Ship->Rival ? TEXT("F 적 항모 공격") : Ship->bInterceptLab ? TEXT("T 미사일 12발    B 방어 방식") : TEXT("T 적 웨이브")), Middle, Bottom - 63 * Scale, 14, Bright, true);
		Label(TEXT("1~0 편대 선택    Z 화면 가운데 적 요격    X 호위    C 귀환    V 자동"), Middle, Bottom - 34 * Scale, 14, Bright, true);
	}
	else
	{
		Label(TEXT("F1 조작"), Middle, Canvas->ClipY - 46 * Scale, 14, Dim, true);
	}
	if (Ship->Outcome > 0 || Ship->Defense.Hull <= 0)
	{
		const float Line = Canvas->ClipY * 0.2f;
		Label(Ship->Outcome > 0 ? TEXT("적 항모 격침") : TEXT("항모 상실"), Middle, Line, 54, Ship->Outcome > 0 ? Bright : Red, true);
		Label(TEXT("Enter 다시 시작"), Middle, Line + 88 * Scale, 16, Bright, true);
	}
}
