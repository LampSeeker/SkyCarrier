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
#include "Fonts/SlateFontInfo.h"
#include "UObject/ConstructorHelpers.h"

ASkyGameMode::ASkyGameMode()
{
	DefaultPawnClass = FParse::Param(FCommandLine::Get(), TEXT("FormationLab")) ? AFormationPawn::StaticClass() : ACarrier::StaticClass();
	HUDClass = ASkyHUD::StaticClass();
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
		const auto Stream = [&](int64 Asset, int64 Photos)
		{
			ACesium3DTileset* Tiles = GetWorld()->SpawnActorDeferred<ACesium3DTileset>(ACesium3DTileset::StaticClass(), FTransform::Identity);
			Tiles->SetTilesetSource(ETilesetSource::FromCesiumIon);
			Tiles->SetIonAssetID(Asset);
			Tiles->SetIonAccessToken(Token);
			Tiles->SetCreatePhysicsMeshes(false);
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
		Stream(1, 2);     // Cesium World Terrain with Bing aerial photos
		Stream(96188, 0); // OpenStreetMap buildings. Google's photorealistic tiles are flat over Seoul.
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
}

void ASkyHUD::Label(const FString& Text, float X, float Y, int32 Size, const FLinearColor& Color, bool bCentered)
{
	const float Scale = Canvas->ClipY / 1080;
	FCanvasTextItem Item(FVector2D(X, Y), FText::FromString(Text), FSlateFontInfo(Font, FMath::Max(8, FMath::RoundToInt(Size * Scale)), "Bold"), Color);
	Item.EnableShadow(FLinearColor(0, 0, 0, 0.7f));
	Item.bCentreX = bCentered;
	Canvas->DrawItem(Item);
}

void ASkyHUD::Bar(const FString& Text, float Y, float Fraction, const FLinearColor& Color)
{
	const float Scale = Canvas->ClipY / 1080;
	Label(Text, 40 * Scale, Y * Scale, 14, FLinearColor::White);
	DrawRect(FLinearColor(0, 0, 0, 0.45f), 130 * Scale, (Y + 4) * Scale, 260 * Scale, 16 * Scale);
	DrawRect(Color, 130 * Scale, (Y + 4) * Scale, 260 * Scale * Fraction, 16 * Scale);
}

void ASkyHUD::Scope(const ACarrier* Ship, float X, float Y, float Radius)
{
	const float Scale = Canvas->ClipY / 1080;
	const FLinearColor Green(0.25f, 1, 0.45f), Dim = Green * FLinearColor(1, 1, 1, 0.3f);
	const auto Ring = [&](float R, const FLinearColor& Color)
	{
		for (int32 I = 0; I < 48; ++I)
		{
			const float A = I * UE_TWO_PI / 48, B = (I + 1) * UE_TWO_PI / 48;
			DrawLine(X + R * FMath::Cos(A), Y + R * FMath::Sin(A), X + R * FMath::Cos(B), Y + R * FMath::Sin(B), Color);
		}
	};
	FCanvasNGonItem Back(FVector2D(X, Y), FVector2D(Radius), 48, FLinearColor(0, 0.05f, 0.02f, 0.55f));
	Back.BlendMode = SE_BLEND_Translucent;
	Canvas->DrawItem(Back);
	for (int32 I = 1; I <= 4; ++I) { Ring(Radius * I / 4, I == 4 ? Green : Dim); }
	DrawLine(X - Radius, Y, X + Radius, Y, Dim);
	DrawLine(X, Y - Radius, X, Y + Radius, Dim);
	const FRotator Heading(0, Ship->GetActorRotation().Yaw, 0);
	const flight::Battle& Battle = *Ship->Battle;
	const auto Place = [&](const FVector& World) // bow up, clamped to the rim
	{
		const FVector V = Heading.UnrotateVector(World - Ship->GetActorLocation()) / (flight::Radar::Range * 100) * Radius;
		return FVector2D(V.Y, -V.X).GetClampedToMaxSize(Radius);
	};
	const auto Blip = [&](const FVector& World, float Size, const FLinearColor& Color)
	{
		const FVector2D P = Place(World);
		DrawRect(Color, X + P.X - Size / 2, Y + P.Y - Size / 2, Size, Size);
		return P;
	};
	for (TActorIterator<ADrone> It(GetWorld()); It; ++It)
	{
		if (!It->bHostile && It->IsAlive()) { Blip(It->GetActorLocation(), 2.5f * Scale, FLinearColor(0.25f, 0.75f, 1)); }
	}
	for (const auto& [Id, Track] : Battle.radar.tracks)
	{
		const FVector At = Centimetres(Track.at);
		const FLinearColor Red(1, 0.25f, 0.15f);
		const FVector2D From = Blip(At, 5 * Scale, Red), To = Place(At + Centimetres(Track.velocity) * 10); // where it will be in 10 s
		DrawLine(X + From.X, Y + From.Y, X + To.X, Y + To.Y, Red);
	}
	for (TActorIterator<AMissile> It(GetWorld()); It; ++It)
	{
		if (It->IsLive()) { Blip(It->GetActorLocation(), 3 * Scale, It->IsInterceptor() ? FLinearColor(0.25f, 0.75f, 1) : FLinearColor(1, 0.8f, 0.1f)); }
	}
	if (Ship->Rival) { Blip(Ship->Rival->GetActorLocation(), 11 * Scale, FLinearColor(1, 0.25f, 0.15f)); }
	Label(FString::Printf(TEXT("AESA  %.0f km   추적 %d"), flight::Radar::Range / 1000, int32(Battle.radar.tracks.size())), X, Y - Radius - 26 * Scale, 13, Green, true);
}

void ASkyHUD::DrawHUD()
{
	Super::DrawHUD();
	if (const auto* Lab = Cast<AFormationPawn>(GetOwningPawn()))
	{
		const float S = Canvas->ClipY / 1080;
		const auto& C = Lab->Course;
		const FLinearColor Mint(.12f,1,.78f), Amber(1,.65f,.12f), White = FLinearColor::White;
		if (Lab->bChoice)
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
			Label(FString::Printf(TEXT("%c"),'A'+I),V.X,V.Y-43*S,18,Ink,true);
		}
		DrawRect(FLinearColor(.005f,.025f,.06f,.8f),0,Canvas->ClipY-56*S,Canvas->ClipX,56*S);
		Label(Lab->bChoice ? TEXT("1 규칙    2 무작위 초기화    3 모방 후 강화학습    |    Space 정지    R 재시작    N 다음    H 난이도") : TEXT("1~4 기존 정책    5 새 정책 단절    6 기존 단절    7 정상    8 경고 차단    9 전체 차단    |    Space 정지    R 재시작    N 다음    H 난이도"),Canvas->ClipX/2,Canvas->ClipY-41*S,17,White,true);
		return;
	}
	const ACarrier* Ship = Cast<ACarrier>(GetOwningPawn());
	if (!Ship)
	{
		return;
	}
	const float Scale = Canvas->ClipY / 1080;
	const FLinearColor Blue(0.25f, 0.75f, 1), Red(1, 0.2f, 0.12f), Grey(0.8f, 0.88f, 0.95f), Gold(1, 0.8f, 0.1f);
	int32 Friends = 0, Foes = 0, Strength[ACarrier::Wings] = {}, Fighting[ACarrier::Wings] = {};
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
			++Strength[It->GetWing()];
			Fighting[It->GetWing()] += It->GetRole() != flight::Role::Form && It->GetRole() != flight::Role::Retire;
		}
		else
		{
			Nearest = FMath::Min(Nearest, FVector::Dist(It->GetActorLocation(), Ship->GetActorLocation()) / 100);
		}
		const FVector Screen = Project(It->GetActorLocation());
		if (Screen.Z > 0)
		{
			const float R = (It->bHostile ? 11 : 6) * Scale;
			const FLinearColor Color = It->bHostile ? Red : It->GetWing() == Ship->Selected ? Gold : Blue * FLinearColor(1, 1, 1, 0.55f);
			DrawLine(Screen.X - R, Screen.Y, Screen.X, Screen.Y - R, Color);
			DrawLine(Screen.X, Screen.Y - R, Screen.X + R, Screen.Y, Color);
			DrawLine(Screen.X + R, Screen.Y, Screen.X, Screen.Y + R, Color);
			DrawLine(Screen.X, Screen.Y + R, Screen.X - R, Screen.Y, Color);
		}
	}

	int32 Missiles = 0;
	for (TActorIterator<AMissile> It(GetWorld()); It; ++It)
	{
		if (It->IsLive())
		{
			const flight::Missile* Missile = Ship->Battle->missile(It->GetId());
			Missiles += Missile && Missile->hostile;
			const FVector Screen = Project(It->GetActorLocation());
			if (Screen.Z > 0)
			{
				DrawRect(It->IsInterceptor() ? Blue : FLinearColor(1, 0.8f, 0.1f), Screen.X - 3 * Scale, Screen.Y - 3 * Scale, 6 * Scale, 6 * Scale);
			}
		}
	}
	if (const ACarrier* Rival = Ship->Rival)
	{
		// The enemy ship: where it is, how far, and what is left of it.
		const float Left = Canvas->ClipX / 2 - 260 * Scale, Health = Rival->Defense.Hull / 100;
		Label(FString::Printf(TEXT("적 아스널 버드   선체 %.0f%%   %.1f km"), Rival->Defense.Hull, FVector::Dist(Rival->GetActorLocation(), Ship->GetActorLocation()) / 100000), Canvas->ClipX / 2, 14 * Scale, 16, Red, true);
		DrawRect(FLinearColor(0, 0, 0, 0.45f), Left, 42 * Scale, 520 * Scale, 10 * Scale);
		DrawRect(Red, Left, 42 * Scale, 520 * Scale * Health, 10 * Scale);
		const FVector Screen = Project(Rival->GetActorLocation());
		if (Screen.Z > 0 && Health > 0)
		{
			const float W = 60 * Scale, H = 26 * Scale, L = 16 * Scale;
			for (const float X : { -1.f, 1.f })
			{
				for (const float Y : { -1.f, 1.f })
				{
					DrawLine(Screen.X + X * W, Screen.Y + Y * H, Screen.X + X * (W - L), Screen.Y + Y * H, Red, 2 * Scale);
					DrawLine(Screen.X + X * W, Screen.Y + Y * H, Screen.X + X * W, Screen.Y + Y * (H - L), Red, 2 * Scale);
				}
			}
		}
	}
	if (Foes && Nearest > flight::Tactics::CommitRange)
	{
		Label(FString::Printf(TEXT("적 %d대 탐지   %.1f km"), Foes, Nearest / 1000), Canvas->ClipX / 2, 60 * Scale, 24, Red, true);
	}
	else if (Missiles)
	{
		Label(FString::Printf(TEXT("미사일 접근 %d   요격 %d   드론 방어 %d"), Missiles, Ship->Battle->intercepted, Ship->Battle->blocked), Canvas->ClipX / 2, 60 * Scale, 24, Red, true);
	}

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
		Label(FString::Printf(TEXT("요격 시험장   %s   요격탄 %d발 남음   발사 %d   격추 %d   겹친 발사 %d"), Defenses[int32(Battle.missileDefense)], Rounds, Battle.shots, Battle.downed, Battle.doubled),
			Canvas->ClipX / 2, 100 * Scale, 18, Blue, true);
		Label(TEXT("T 미사일 12발   B 방어 방식   R 귀환 후 Space 출격으로 요격탄 보급"), Canvas->ClipX / 2, 130 * Scale, 14, Grey, true);
	}

	for (const flight::Threat& Threat : Ship->Battle->commander.threats)
	{
		const FVector Screen = Project(Centimetres(Threat.at));
		if (Screen.Z > 0)
		{
			Label(FString::Printf(TEXT("%d대  %.1f km"), int32(Threat.contacts.size()), Threat.range / 1000), Screen.X, Screen.Y - 46 * Scale, 13, Red, true);
		}
	}
	// What every wing is doing. The number is the key that selects it.
	for (int32 I = 0, Row = 0; I < ACarrier::Wings; ++I)
	{
		if (!Strength[I])
		{
			continue;
		}
		const flight::Mission Mission = Ship->Battle->commander.mission(I);
		const TCHAR* Doing = Mission == flight::Mission::Return ? TEXT("귀환") : Mission == flight::Mission::Escort ? TEXT("호위")
			: Mission == flight::Mission::Intercept ? TEXT("요격 명령") : Mission == flight::Mission::Strike ? TEXT("항모 공격") : Fighting[I] ? TEXT("자동 · 교전") : TEXT("자동 · 대기");
		Label(FString::Printf(TEXT("%s%d편대  %d대  %s"), Ship->Selected == I ? TEXT("▶ ") : TEXT(""), I + 1, Strength[I], Doing),
			Canvas->ClipX - 270 * Scale, (70 + 28 * Row++) * Scale, 14, Ship->Selected == I ? Gold : Fighting[I] ? Blue : Grey);
	}

	Scope(Ship, Canvas->ClipX - 170 * Scale, Canvas->ClipY - 180 * Scale, 130 * Scale);
	Bar(TEXT("선체"), 70, Ship->Defense.Hull / 100, Ship->Defense.Hull > 35 ? FLinearColor(0.3f, 0.85f, 0.45f) : Red);
	Bar(TEXT("출력"), 100, Ship->Throttle, FLinearColor(1, 0.65f, 0.2f));
	Label(FString::Printf(TEXT("속도 %.0f km/h   고도 %.0f m   방위 %03.0f"), Ship->Velocity.Size() * 0.036, Ship->GetActorLocation().Z / 100,
		FRotator::ClampAxis(Ship->GetActorRotation().Yaw + 90)), 40 * Scale, 136 * Scale, 14, Grey);
	int32 Running = 0;
	for (const bool bOn : Ship->Flight->engineRunning)
	{
		Running += bOn;
	}
	const double Alpha = FMath::RadiansToDegrees(Ship->Flight->alpha());
	Label(FString::Printf(TEXT("받음각 %.1f°   하중 %.2f G   엔진 %d/8%s"), Alpha, Ship->Flight->loadFactor(), Running, Alpha > 10.5 ? TEXT("   [실속 주의]") : TEXT("")),
		40 * Scale, 220 * Scale, 14, Alpha > 10.5 || Running < 8 ? Red : Grey);
	Label(FString::Printf(TEXT("드론 %d 출격 / %d 대기%s"), Friends, Ship->Stock, Ship->bRecall ? TEXT("   [귀환 중]") : TEXT("")), 40 * Scale, 164 * Scale, 14, Blue);
	Label(Ship->Rival ? FString::Printf(TEXT("적 드론 %d 탐지   격추 %d"), Foes, Ship->Battle->kills) : FString::Printf(TEXT("웨이브 %d   적 %d   격추 %d"), Ship->Wave, Foes, Ship->Battle->kills), 40 * Scale, 192 * Scale, 14, Foes ? Red : Grey);
	Label(Ship->Rival ? TEXT("1~0 편대 선택(없으면 전체)   F 적 항모 공격   Z 화면 가운데 적 요격   X 호위   C 귀환   V 자동") : TEXT("1~0 편대 선택(없으면 전체)   Z 화면 가운데 적 요격   X 호위   C 귀환   V 자동"),
		Canvas->ClipX / 2, Canvas->ClipY - 74 * Scale, 13, Ship->Selected >= 0 ? Gold : Grey, true);
	Label(Ship->Rival ? TEXT("W/S 출력   A/D 선회   Q/E 하강·상승   마우스 시점·휠 거리   Space 드론 출격   R 귀환") : TEXT("W/S 출력   A/D 선회   Q/E 하강·상승   마우스 시점·휠 거리   Space 드론 출격   R 귀환   T 적 웨이브"),
		Canvas->ClipX / 2, Canvas->ClipY - 48 * Scale, 13, Grey, true);
	if (Ship->Outcome > 0)
	{
		Label(TEXT("승리 - 적 항모 격침.  Enter로 다시 시작"), Canvas->ClipX / 2, Canvas->ClipY * 0.4f, 34, Gold, true);
	}
	else if (Ship->Defense.Hull <= 0)
	{
		Label(TEXT("항모 상실 - Enter로 다시 시작"), Canvas->ClipX / 2, Canvas->ClipY * 0.4f, 34, Red, true);
	}
}
