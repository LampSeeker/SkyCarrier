#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Carrier.h"
#include "FormationPawn.h"
#include "Drone.h"
#include "DynamicRHI.h"
#include "Effects.h"
#include "Wreck.h"
#include "NiagaraEmitter.h"
#include "NiagaraScript.h"
#include "Engine/Engine.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "Misc/Paths.h"
#include "Missile.h"
#include "RenderTimer.h"
#include "Tests/AutomationCommon.h"
#include "UnrealClient.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDefenseTest, "SkyCarrier.Defense",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FDefenseTest::RunTest(const FString&)
{
	FCarrierDefense D;
	TestFalse("unshielded hit reaches the hull", D.Hit(10));
	TestEqual("hull", D.Hull, 90.f);
	D.ToggleShield();
	TestTrue("shield absorbs", D.Hit(100));
	TestEqual("hull untouched", D.Hull, 90.f);
	TestFalse("empty shield drops", D.bShield);
	D.ToggleShield();
	TestFalse("empty shield cannot restart", D.bShield);
	D.Tick(10);
	D.ToggleShield();
	TestTrue("recharged shield restarts", D.bShield);
	D.Tick(1000);
	TestFalse("shield runs out", D.bShield);
	return true;
}

// These play the real map, so they need -game. They are independent and can run in separate processes.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEscortTest, "SkyCarrier.Play.Escort", EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FOrdersTest, "SkyCarrier.Play.Orders", EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FBattleTest, "SkyCarrier.Play.Battle", EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

namespace
{
	ACarrier* FindShip()
	{
		for (const FWorldContext& Context : GEngine->GetWorldContexts())
		{
			if (Context.WorldType == EWorldType::Game)
			{
				return Cast<ACarrier>(Context.World()->GetFirstPlayerController()->GetPawn());
			}
		}
		return nullptr;
	}

	int32 Count(bool bHostile)
	{
		int32 N = 0;
		for (TActorIterator<ADrone> It(FindShip()->GetWorld()); It; ++It)
		{
			N += It->bHostile == bHostile && It->IsAlive();
		}
		return N;
	}

	void Do(TFunction<void()> Step)
	{
		ADD_LATENT_AUTOMATION_COMMAND(FFunctionLatentCommand([Step] { Step(); return true; }));
	}

	void Until(FAutomationTestBase* Test, const TCHAR* What, float Timeout, TFunction<bool()> Done)
	{
		ADD_LATENT_AUTOMATION_COMMAND(FFunctionLatentCommand([=, Start = 0.0]() mutable
		{
			Start = Start ? Start : FPlatformTime::Seconds();
			if (Done())
			{
				return true;
			}
			if (FPlatformTime::Seconds() - Start < Timeout)
			{
				return false;
			}
			Test->AddError(FString::Printf(TEXT("timed out: %s"), What));
			return true;
		}));
	}

	/** Waits for the first pairs to go out and checks that the formation stood by then. */
	void FormedUp(FAutomationTestBase* Test)
	{
		Until(Test, TEXT("pairs close in side by side"), 80, [Test]
		{
			int32 Out = 0, Ready = 0, Pairs = 0;
			for (TActorIterator<ADrone> It(FindShip()->GetWorld()); It; ++It)
			{
				if (!It->bHostile && It->IsAlive())
				{
					++Out;
					Ready += FVector::Dist(It->GetActorLocation(), It->Post()) < 30000;
					Pairs += It->GetRole() == flight::Role::Spread;
				}
			}
			if (!Pairs)
			{
				return false;
			}
			UE_LOG(LogTemp, Display, TEXT("FORMED %d of %d on station when the pairs went out"), Ready, Out);
			Test->TestTrue("the formation stood before contact", Ready >= Out * 0.9);
			return true;
		});
	}

	void Shot(const TCHAR* Name)
	{
		// No frame to capture under NullRHI. A wall-clock wait can skip the whole encounter in benchmark mode.
		if (FParse::Param(FCommandLine::Get(), TEXT("nullrhi"))) { return; }
		Do([Name] { FScreenshotRequest::RequestScreenshot(FPaths::ProjectSavedDir() / TEXT("Shots") / Name + TEXT(".png"), true, false); });
		ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(0.5f));
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFormationTest, "SkyCarrier.Formation", EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FFormationTest::RunTest(const FString&)
{
	if (!FParse::Param(FCommandLine::Get(),TEXT("FormationLab"))) { AddInfo(TEXT("Use -FormationLab for the flight course")); return true; }
	AFormationPawn* Lab = nullptr;
	for (const auto& Context : GEngine->GetWorldContexts())
	{
		if (Context.World() && Context.World()->IsGameWorld() && Context.World()->GetFirstPlayerController())
		{
			Lab = Cast<AFormationPawn>(Context.World()->GetFirstPlayerController()->GetPawn());
			if (Lab) { break; }
		}
	}
	if (!TestNotNull("formation pawn possessed", Lab)) { return false; }
	TestFalse("course has no carrier", bool(TActorIterator<ACarrier>(Lab->GetWorld())));
	TestFalse("course has no combat drones", bool(TActorIterator<ADrone>(Lab->GetWorld())));
	Lab->Restart();
	if (Lab->bTeam)
	{
		Until(this,TEXT("replacement"),75,[Lab] { return Lab->Course.time() >= 20.5; });
		Shot(TEXT("survey_handover"));
		Until(this,TEXT("survey return"),180,[Lab] { return Lab->Finished(); });
		Do([this,Lab]
		{
			TestTrue("camera task reassigned",Lab->Team.failed>=0 && Lab->Team.replacement>=0 && Lab->Team.failed!=Lab->Team.replacement);
			TestTrue("coverage, separation and return",Lab->Team.success(Lab->Course));
			TestTrue("powered forward flight",Lab->Motion.samples>0 && Lab->Motion.minForward>0 && !Lab->Motion.invalid && !Lab->Motion.flipped);
		});
		return true;
	}
	if (Lab->bChoice)
	{
		Until(this,TEXT("survey final leg"),90,[Lab] { return Lab->Course.time() >= 36; });
		Shot(TEXT("formation_survey"));
		Until(this,TEXT("survey complete"),20,[Lab] { return Lab->Finished(); });
		Do([this,Lab]
		{
			TestEqual("three acknowledged assignments",Lab->Survey.requests,3);
			TestTrue("no pair contact",Lab->Course.stats.gap>2*formation::Radius);
			if (Lab->Seed==90000 && !Lab->bStress)
			{
				TestTrue("sample course passed",Lab->Survey.pass(Lab->Course));
				for (int Count : Lab->Survey.counts) { TestEqual("sample shape used once",Count,1); }
			}
		});
		return true;
	}
	Until(this,TEXT("first obstacle"),60,[Lab] { return Lab->Course.time() >= 10.5; });
	Shot(TEXT("formation_course"));
	if (Lab->ObservationMode() == formation::Mode::Outage)
	{
		Until(this,TEXT("link restored"),90,[Lab] { return Lab->Course.tick >= Lab->Course.onlineAt; });
		Shot(TEXT("formation_reconnect"));
	}
	Until(this,TEXT("course completed"),120,[Lab] { return Lab->Course.done(); });
	Do([this,Lab]
	{
		const auto& C = Lab->Course;
		TestTrue("withdrawal", !C.craft[C.departing].active);
		TestTrue("clear towers", C.stats.clear > 0);
		TestTrue("keep separation", C.stats.gap > 2 * formation::Radius);
		TestTrue("form a new V", C.stats.reformed);
		if (Lab->ObservationMode() == formation::Mode::Outage)
		{
			TestTrue("stable shape after reconnect", C.stats.rejoined && C.stats.rejoin >= 1);
		}
	});
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FInterceptTest, "SkyCarrier.Intercept", EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FInterceptTest::RunTest(const FString&)
{
	if (!FParse::Param(FCommandLine::Get(), TEXT("InterceptLab"))) { AddInfo(TEXT("Use -InterceptLab for the missile defence range")); return true; }
	if (!TestNotNull("carrier possessed", FindShip())) { return false; }
	FindShip()->GetController()->SetIgnoreLookInput(true);
	Until(this, TEXT("a flight is out"), 20, [] { return Count(false) == 8; });
	ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(8));
	Do([] { FindShip()->StartSalvo(); });
	Until(this, TEXT("interceptors away"), 20, [] { return FindShip()->Battle->shots >= 4; });
	Shot(TEXT("intercept"));
	Until(this, TEXT("salvo over"), 60, [] { return FindShip()->Battle->inbound() == 0; });
	Do([this]
	{
		const flight::Battle& Battle = *FindShip()->Battle;
		UE_LOG(LogTemp, Display, TEXT("INTERCEPT fired %d, downed %d, ship guns %d, hull %.0f, drones %d"), Battle.shots, Battle.downed, Battle.intercepted, FindShip()->Defense.Hull, Count(false));
		TestTrue("interceptors down missiles", Battle.downed > 0);
		TestEqual("no drone is spent", Count(false), 8);
	});
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSkyFleetTest, "SkyCarrier.Fleet", EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FSkyFleetTest::RunTest(const FString&)
{
	const bool Duel = FParse::Param(FCommandLine::Get(), TEXT("Duel"));
	if ((!Duel && !FParse::Param(FCommandLine::Get(), TEXT("Hierarchy"))) || !FParse::Param(FCommandLine::Get(), TEXT("JointStack")))
	{
		AddInfo(TEXT("Use -Hierarchy -JointStack or -Duel -JointStack"));
		return true;
	}
	ACarrier* Ship = FindShip();
	if (!TestNotNull("carrier possessed", Ship) ||
		!TestTrue("learned fleet loaded", Ship->Battle->team.link.enabled && Ship->bAutoLaunch)) { return false; }
	TestEqual("rival only in duel", Ship->Rival != nullptr, Duel);
	if (!Duel)
	{
		TestTrue("initial wave active", Ship->Wave > 0 && Ship->Battle->count(true) > 0);
		TestTrue("single carrier hierarchy", Ship->Battle->hierarchy && !Ship->Battle->hierarchy->hasRival);
	}
	const bool Silent = FParse::Param(FCommandLine::Get(), TEXT("NoPeerMessages"));
	Until(this, TEXT("autonomous fleet active"), 120, [Ship, Silent]
	{
		const auto& Link = Ship->Battle->team.link;
		return Ship->Outcome || (Link.sorties >= 2 && Link.decisions >= 100 && (Silent || Link.changed > 0));
	});
	Do([this, Ship, Silent]
	{
		const auto& Link = Ship->Battle->team.link;
		TestTrue("automatic sorties", Link.sorties >= 2);
		TestTrue("worker actions", Link.decisions >= 100);
		TestTrue("message ablation", Silent ? Link.deliveries == 0 && Link.changed == 0 : Link.deliveries > 0 && Link.changed > 0);
		UE_LOG(LogTemp, Display, TEXT("FLEET sorties %d holds %d decisions %d delivered %d changed %d"),
			Link.sorties, Link.holds, Link.decisions, Link.deliveries, Link.changed);
	});
	Shot(Silent ? TEXT("fleet_silent") : TEXT("fleet_seoul"));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FSkyAutoLaunchTest, "SkyCarrier.AutoLaunch", EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FSkyAutoLaunchTest::RunTest(const FString&)
{
	if (!FParse::Param(FCommandLine::Get(), TEXT("Duel"))) { AddInfo(TEXT("Use -Duel")); return true; }
	ACarrier* Ship = FindShip();
	if (!TestNotNull("carrier possessed", Ship)) { return false; }
	if (FParse::Param(FCommandLine::Get(), TEXT("ManualLaunch")))
	{
		TestFalse("manual override", Ship->bAutoLaunch);
		return true;
	}
	TestTrue("automatic launch enabled", Ship->bAutoLaunch);
	Until(this, TEXT("friendly wing launched without input"), 30, [] { return Count(false) >= 8; });
	Do([this,Ship]
	{
		TestTrue("friendly bays released a wing", Ship->Stock <= ACarrier::MaxStock - 8);
		Ship->Recall(true);
	});
	ADD_LATENT_AUTOMATION_COMMAND(FFunctionLatentCommand([this, Ship, Start = -1., Bays = 0]() mutable
	{
		const double Now = Ship->GetWorld()->GetTimeSeconds();
		if (Start < 0) { Start = Now; Bays = Ship->Stock; }
		if (Now - Start < flight::Captain::Period + 2) { return false; }
		TestTrue("recall prevents reinforcement", Ship->Stock >= Bays);
		Ship->Recall(false);
		return true;
	}));
	Until(this, TEXT("automatic launch resumes"), 40, [] { return Count(false) >= 16; });
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FDuelTest, "SkyCarrier.Duel", EAutomationTestFlags::ClientContext | EAutomationTestFlags::ProductFilter)

bool FDuelTest::RunTest(const FString&)
{
	if (!FParse::Param(FCommandLine::Get(), TEXT("Duel"))) { AddInfo(TEXT("Use -Duel for carrier against carrier")); return true; }
	if (!TestNotNull("carrier possessed", FindShip()) || !TestNotNull("the enemy has a ship", FindShip()->Rival.Get())) { return false; }
	FindShip()->GetController()->SetIgnoreLookInput(true);
	Do([] { FindShip()->GetController()->SetControlRotation((FindShip()->Rival->GetActorLocation() - FindShip()->GetActorLocation()).Rotation() + FRotator(-6, 8, 0)); });
	Do([] { for (int32 I = 0; I < 4; ++I) { FindShip()->LaunchDrones(); } });
	Until(this, TEXT("both ships launch"), 40, [] { return Count(false) >= 24 && Count(true) >= 8; });
	Do([this]
	{
		const ACarrier* Rival = FindShip()->Rival;
		for (TActorIterator<ADrone> It(FindShip()->GetWorld()); It; ++It)
		{
			if (It->bHostile) { TestTrue("enemy drones come from their ship", FVector::Dist(It->GetActorLocation(), Rival->GetActorLocation()) < 500000); }
		}
		TestTrue("its bays empty", Rival->Stock < ACarrier::MaxStock);
		for (const int32 Wing : { 1, 3 }) { FindShip()->Selected = Wing; FindShip()->OrderWings(flight::Mission::Strike); }
		FindShip()->Selected = -1;
	});
	Shot(TEXT("8_duel"));
	Do([]
	{
		const ACarrier* Rival = FindShip()->Rival;
		const FVector At = Rival->GetActorLocation() + FVector(-90000, -60000, 35000);
		ACameraActor* Camera = FindShip()->GetWorld()->SpawnActor<ACameraActor>(At, (Rival->GetActorLocation() - At).Rotation());
		Camera->AttachToActor(FindShip()->Rival, FAttachmentTransformRules::KeepWorldTransform);
		Camera->GetCameraComponent()->SetConstraintAspectRatio(false); // no black bars on a wide screen
		FindShip()->GetWorld()->GetFirstPlayerController()->SetViewTarget(Camera);
	});
	Shot(TEXT("8_rival"));
	Until(this, TEXT("the strike hits the enemy ship"), 150, [] { return FindShip()->Rival->Defense.Hull < 97; });
	Shot(TEXT("8_strike"));
	Do([] { FindShip()->GetWorld()->GetFirstPlayerController()->SetViewTarget(FindShip()); });
	Do([this]
	{
		UE_LOG(LogTemp, Display, TEXT("DUEL hull %.0f, enemy hull %.0f, out %d and %d"), FindShip()->Defense.Hull, FindShip()->Rival->Defense.Hull, Count(false), Count(true));
		TestTrue("both fly on", FindShip()->GetActorLocation().Z > 150000 && FindShip()->Rival->GetActorLocation().Z > 150000);
		if (!FindShip()->Outcome) { FindShip()->Rival->TakeHit(200); }
	});
	Until(this, TEXT("the duel is decided"), 5, [] { return FindShip()->Outcome != 0; });
	ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(1));
	Shot(TEXT("8_won"));
	Do([this] { TestEqual("a sunk enemy is a win", FindShip()->Outcome, 1); });
	return true;
}

bool FEscortTest::RunTest(const FString&)
{
	if (!TestNotNull("carrier possessed", FindShip()))
	{
		return false;
	}
	FindShip()->GetController()->SetIgnoreLookInput(true); // the real mouse must not move the test camera
	TSet<FIntVector> Slots;
	for (int32 I = 0; I < ACarrier::MaxStock; ++I)
	{
		Slots.Add(FIntVector(ACarrier::BaySlot(I).GetLocation()));
	}
	TestEqual("every drone has its own bay slot", Slots.Num(), ACarrier::MaxStock);
	const FVector Start = FindShip()->GetActorLocation();
	Until(this, TEXT("carrier moves 500 m"), 15, [Start] { return FVector::Dist(FindShip()->GetActorLocation(), Start) > 50000; });
	Shot(TEXT("1_flight"));
	Do([] { FindShip()->GetController()->SetControlRotation(FRotator(-22, 218, 0)); });
	Shot(TEXT("1_front"));
	Do([] { FindShip()->GetController()->SetControlRotation(FRotator(28, 160, 0)); });
	Shot(TEXT("1_belly"));
	Do([] { FindShip()->GetController()->SetControlRotation(FRotator(-16, 28, 0)); });
	Do([] { FindShip()->LaunchDrones(); FindShip()->LaunchDrones(); });
	Until(this, TEXT("two flights airborne"), 10, [] { return Count(false) == 16 && FindShip()->Stock == 64; });
	Do([]
	{
		const FVector Offset(-900, -900, 700); // close-up riding along with one drone
		ACameraActor* Camera = FindShip()->GetWorld()->SpawnActor<ACameraActor>();
		Camera->AttachToActor(*TActorIterator<ADrone>(FindShip()->GetWorld()), FAttachmentTransformRules::KeepRelativeTransform);
		Camera->SetActorRelativeTransform(FTransform((-Offset).Rotation(), Offset));
		FindShip()->GetWorld()->GetFirstPlayerController()->SetViewTarget(Camera);
	});
	Shot(TEXT("2_unfolding"));
	ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(5));
	Shot(TEXT("2_drone"));
	Do([this]
	{
		for (TActorIterator<ADrone> It(FindShip()->GetWorld()); It; ++It)
		{
			TestEqual("wings spread in escort", It->GetFold(), 0.f);
		}
		FindShip()->GetWorld()->GetFirstPlayerController()->SetViewTarget(FindShip());
	});
	Shot(TEXT("2_escort"));
	Do([] { FindShip()->Recall(true); });
	const TSharedRef<TMap<FName, float>> LastFold = MakeShared<TMap<FName, float>>();
	Until(this, TEXT("all drones recovered"), 40, [LastFold]
	{
		for (TActorIterator<ADrone> It(FindShip()->GetWorld()); It; ++It)
		{
			LastFold->Add(It->GetFName(), It->GetFold());
		}
		return FindShip()->Stock == 80;
	});
	Do([this, Start, LastFold]
	{
		for (const auto& Drone : *LastFold)
		{
			TestTrue("wings folded on entering the bay", Drone.Value > 0.95f);
		}
		TestTrue("hands-off flight holds altitude within 100 m", FMath::Abs(FindShip()->GetActorLocation().Z - Start.Z) < 10000);
		TestTrue("wing carries the weight", FMath::IsNearlyEqual(FindShip()->Flight->loadFactor(), 1., 0.1));
	});
	return true;
}

// Logs frame cost with 24 drones out, then with one suspect at a time turned down. Run it alone.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FPerfTest, "SkyCarrier.Perf", EAutomationTestFlags::ClientContext | EAutomationTestFlags::PerfFilter)

bool FPerfTest::RunTest(const FString&)
{
	if (!TestNotNull("carrier possessed", FindShip()))
	{
		return false;
	}
	FindShip()->GetController()->SetIgnoreLookInput(true);
	const auto Run = [](const FString& Commands)
	{
		TArray<FString> Each;
		Commands.ParseIntoArray(Each, TEXT("|"));
		for (const FString& Command : Each)
		{
			Do([Command] { GEngine->Exec(FindShip()->GetWorld(), *Command); });
		}
	};
	Run(TEXT("r.VSync 0"));
	Run(TEXT("t.MaxFPS 0"));
	Do([] { for (int32 I = 0; I < 3; ++I) { FindShip()->LaunchDrones(); } });
	Until(this, TEXT("drones out"), 10, [] { return Count(false) == 24; });
	ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(4));
	const TPair<const TCHAR*, const TCHAR*> Cases[] = {
		{ TEXT(""), TEXT("") },
		{ TEXT("sg.ShadowQuality 2"), TEXT("sg.ShadowQuality 3") },
		{ TEXT("sg.GlobalIlluminationQuality 2"), TEXT("sg.GlobalIlluminationQuality 3") },
		{ TEXT("sg.ReflectionQuality 2"), TEXT("sg.ReflectionQuality 3") },
		{ TEXT("sg.EffectsQuality 2"), TEXT("sg.EffectsQuality 3") },
		{ TEXT("sg.PostProcessQuality 2"), TEXT("sg.PostProcessQuality 3") },
		{ TEXT("sg.AntiAliasingQuality 2"), TEXT("sg.AntiAliasingQuality 3") },
		{ TEXT("r.VolumetricCloud 0"), TEXT("r.VolumetricCloud 1") },
		{ TEXT("sg.ShadowQuality 2|sg.GlobalIlluminationQuality 2|sg.ReflectionQuality 2|sg.EffectsQuality 2|sg.PostProcessQuality 2|sg.AntiAliasingQuality 2"), TEXT("") },
	};
	for (const auto& Case : Cases)
	{
		Run(Case.Key);
		ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(1.5f));
		ADD_LATENT_AUTOMATION_COMMAND(FFunctionLatentCommand([Name = FString(Case.Key), Start = 0.0, Last = 0.0, Worst = 0.0, Gpu = 0.0, Frames = 0]() mutable
		{
			const double Now = FPlatformTime::Seconds();
			if (Start == 0)
			{
				Start = Last = Now;
				return false;
			}
			Worst = FMath::Max(Worst, Now - Last);
			Last = Now;
			Gpu += FPlatformTime::ToMilliseconds(RHIGetGPUFrameCycles());
			++Frames;
			if (Now - Start < 2.5)
			{
				return false;
			}
			UE_LOG(LogTemp, Display, TEXT("PERF %-48s frame %.1f ms  gpu %.1f ms  worst %.1f ms"), Name.IsEmpty() ? TEXT("as shipped") : *Name, (Now - Start) * 1000 / Frames, Gpu / Frames, Worst * 1000);
			return true;
		}));
		if (!*Case.Key || !*Case.Value)
		{
			Shot(*Case.Key ? TEXT("6_high") : TEXT("6_epic"));
		}
		Run(Case.Value);
	}
	return true;
}

// Plays the wave given by -Wave= against -Flights= launches of eight and logs who wins and the frame time. Run it alone.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FLateTest, "SkyCarrier.Late", EAutomationTestFlags::ClientContext | EAutomationTestFlags::PerfFilter)

bool FLateTest::RunTest(const FString&)
{
	if (!TestNotNull("carrier possessed", FindShip()))
	{
		return false;
	}
	FindShip()->GetController()->SetIgnoreLookInput(true);
	int32 Flights = 5;
	FParse::Value(FCommandLine::Get(), TEXT("Flights="), Flights);
	GEngine->Exec(FindShip()->GetWorld(), TEXT("r.VSync 0"));
	GEngine->Exec(FindShip()->GetWorld(), TEXT("t.MaxFPS 0"));
	Do([Flights] { FindShip()->StartWave(); for (int32 I = 0; I < Flights; ++I) { FindShip()->LaunchDrones(); } });
	FormedUp(this);
	Shot(TEXT("5_formation"));
	Until(this, TEXT("a missile flies"), 60, [] { return bool(TActorIterator<AMissile>(FindShip()->GetWorld())); });
	Do([]
	{
		if (TActorIterator<AMissile> Missile(FindShip()->GetWorld()); Missile)
		{
			const FVector Offset(1200, -2200, 900); // close-up riding along
			ACameraActor* Camera = FindShip()->GetWorld()->SpawnActor<ACameraActor>();
			Camera->AttachToActor(*Missile, FAttachmentTransformRules::KeepRelativeTransform);
			Camera->SetActorRelativeTransform(FTransform((-Offset).Rotation(), Offset));
			FindShip()->GetWorld()->GetFirstPlayerController()->SetViewTarget(Camera);
		}
	});
	Shot(TEXT("5_missile"));
	Do([] { FindShip()->GetWorld()->GetFirstPlayerController()->SetViewTarget(FindShip()); });
	ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(4));
	Shot(TEXT("5_late"));
	Do([]
	{
		for (TActorIterator<ADrone> It(FindShip()->GetWorld()); It; ++It)
		{
			if (!It->bHostile && It->GetRole() == flight::Role::Engage) // behind one that attacks
			{
				const FVector At = It->GetActorLocation(), Ahead = It->GetActorForwardVector();
				ACameraActor* Camera = FindShip()->GetWorld()->SpawnActor<ACameraActor>(At - Ahead * 4500 + FVector(0, 0, 1200), Ahead.Rotation());
				Camera->AttachToActor(*It, FAttachmentTransformRules::KeepWorldTransform);
				FindShip()->GetWorld()->GetFirstPlayerController()->SetViewTarget(Camera);
				break;
			}
		}
	});
	Shot(TEXT("5_dogfight"));
	Do([] { FindShip()->GetWorld()->GetFirstPlayerController()->SetViewTarget(FindShip()); });
	Until(this, TEXT("one side wins"), 240, [Flights, Start = 0.0, Last = 0.0, Worst = 0.0, Frames = 0]() mutable
	{
		const double Now = FPlatformTime::Seconds();
		Start = Start ? Start : Now;
		Worst = Last ? FMath::Max(Worst, Now - Last) : 0;
		Last = Now;
		++Frames;
		const ACarrier* Ship = FindShip();
		const bool bOver = Count(true) == 0 || Ship->Defense.Hull <= 0;
		if (bOver || Now - Start > 235)
		{
			UE_LOG(LogTemp, Display, TEXT("LATE wave %d, %d launched: %.0f s, hull %.0f, drones left %d, hostiles left %d, intercepted %d, blocked %d, frame %.1f ms, worst %.1f ms"), Ship->Wave, Flights * 8,
				Now - Start, Ship->Defense.Hull, Count(false) + Ship->Stock, Count(true), Ship->Battle->intercepted, Ship->Battle->blocked, (Now - Start) * 1000 / Frames, Worst * 1000);
		}
		return bOver;
	});
	return true;
}

// Every effect side by side at several ages, for looking at. Counts what is still running after they should be over.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FEffectsTest, "SkyCarrier.Effects", EAutomationTestFlags::ClientContext | EAutomationTestFlags::PerfFilter)

bool FEffectsTest::RunTest(const FString&)
{
	for (const TCHAR* Name : { TEXT("NS_Blast"), TEXT("NS_Hit"), TEXT("NS_Burn"), TEXT("NS_Trail") })
	{
		// Saved before its last compile, an emitter runs the bare template: a white dot.
		UNiagaraSystem* System = LoadObject<UNiagaraSystem>(nullptr, *FString::Printf(TEXT("/Game/Effects/%s"), Name));
		System->WaitForCompilationComplete();
		for (const FNiagaraEmitterHandle& Emitter : System->GetEmitterHandles())
		{
			TestTrue(FString::Printf(TEXT("%s %s is compiled"), Name, *Emitter.GetName().ToString()), Emitter.GetEmitterData()->UpdateScriptProps.Script->GetVMExecutableData().Attributes.ContainsByPredicate(
				[](const FNiagaraVariableBase& Attribute) { return Attribute.GetName() == "Color"; }));
		}
	}
	if (!TestNotNull("carrier possessed", FindShip())) { return false; }
	FindShip()->GetController()->SetIgnoreLookInput(true);
	const auto Active = [](const TCHAR* System)
	{
		int32 N = 0;
		for (TObjectIterator<UNiagaraComponent> It; It; ++It) { N += It->GetWorld() == FindShip()->GetWorld() && It->IsActive() && It->GetAsset() && It->GetAsset()->GetName() == System; }
		return N;
	};
	const TSharedRef<FVector> Eye = MakeShared<FVector>();
	Do([Eye]
	{
		*Eye = FindShip()->GetActorLocation() + FVector(0, 0, 60000);
		FindShip()->GetWorld()->GetFirstPlayerController()->SetViewTarget(FindShip()->GetWorld()->SpawnActor<ACameraActor>(*Eye, FRotator(-4, 90, 0)));
	});
	ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(2));
	const float Ages[] = { 2.4f, 1.4f, 0.8f, 0.4f, 0.18f, 0.06f };
	for (int32 I = 0; I < 6; ++I)
	{
		Do([Eye, I]
		{
			const auto Row = [&](const TCHAR* Name, double Ahead, double Up, double Step)
			{
				UNiagaraSystem* System = LoadObject<UNiagaraSystem>(nullptr, *FString::Printf(TEXT("/Game/Effects/%s"), Name));
				Effects::Burst(FindShip(), System, *Eye + FVector((2.5 - I) * -Step, Ahead, Up), 1, FVector::ZeroVector);
			};
			Row(TEXT("NS_Blast"), 60000, 6000, 14000);
			Row(TEXT("NS_Hit"), 16000, -3200, 3200);
		});
		ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(I < 5 ? Ages[I] - Ages[I + 1] : Ages[I]));
	}
	Do([this, Active] { TestTrue("explosions run", Active(TEXT("NS_Blast")) >= 5); });
	Shot(TEXT("9_effects"));
	ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(5));
	Do([this, Active] { TestEqual("explosions end", Active(TEXT("NS_Blast")) + Active(TEXT("NS_Hit")), 0); });
	Do([] { FindShip()->GetWorld()->GetFirstPlayerController()->SetViewTarget(FindShip()); FindShip()->Defense.Hull = 60; });
	ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(5));
	Do([this, Active] { TestEqual("three wrecked engines burn", Active(TEXT("NS_Burn")), 3); });
	Shot(TEXT("9_burning"));
	const auto Wrecks = []
	{
		int32 N = 0;
		for (TActorIterator<AWreck> It(FindShip()->GetWorld()); It; ++It) { ++N; }
		return N;
	};
	Do([this, Wrecks] { TestEqual("the rotors of three engines are gone", Wrecks(), 6); });
	const TSharedRef<double> Whole = MakeShared<double>(0);
	Do([Whole] { *Whole = FindShip()->Flight->wingArea(); FindShip()->Defense.Hull = 45; });
	ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(1.2f));
	Do([this, Whole] { TestTrue("the lost tip carries nothing any more", FindShip()->Flight->wingArea() < *Whole * 0.95); });
	Shot(TEXT("9_tip"));
	Do([] { FindShip()->Defense.Hull = 0; });
	ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(2));
	Shot(TEXT("9_lost"));
	ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(2));
	Shot(TEXT("9_lost_b"));
	Do([this]
	{
		// Four seconds in, the right wing and part of the left one are gone. No fire may stay behind in the air.
		int32 Astray = 0, OnWrecks = 0;
		for (TObjectIterator<UNiagaraComponent> It; It; ++It)
		{
			if (It->GetWorld() != FindShip()->GetWorld() || !It->IsActive() || !It->GetAsset() || It->GetAsset()->GetName() != TEXT("NS_Burn") || !It->GetAttachParent()) { continue; }
			const bool bOnShip = It->GetAttachParent()->GetOwner() == FindShip();
			OnWrecks += !bOnShip;
			Astray += bOnShip && FindShip()->IsTorn(ACarrier::SectionAt(It->GetRelativeLocation().Y));
		}
		TestEqual("fires where the wing is gone", Astray, 0);
		TestTrue("wrecks burn on their way down", OnWrecks > 0);
	});
	ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(4));
	Shot(TEXT("9_lost_c"));
	Do([this] { TestTrue("a lost ship noses over", FindShip()->GetActorRotation().Pitch < 0); });
	Until(this, TEXT("every wreck comes down"), 60, [Wrecks] { return Wrecks() == 0; });
	return true;
}

// Both sides' first drones in a duel, some 60 at once: frame cost from the ship and from inside the fight. Needs -Duel, run it alone.
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FFightTest, "SkyCarrier.Fight", EAutomationTestFlags::ClientContext | EAutomationTestFlags::PerfFilter)

bool FFightTest::RunTest(const FString&)
{
	if (!TestNotNull("carrier possessed", FindShip()) || !TestNotNull("the enemy has a ship", FindShip()->Rival.Get())) { return false; }
	FindShip()->GetController()->SetIgnoreLookInput(true);
	GEngine->Exec(FindShip()->GetWorld(), TEXT("r.VSync 0"));
	GEngine->Exec(FindShip()->GetWorld(), TEXT("t.MaxFPS 0"));
	const auto Measure = [](const TCHAR* View, float Length)
	{
		ADD_LATENT_AUTOMATION_COMMAND(FFunctionLatentCommand([View, Length, Last = 0.0, Sum = 0.0, Game = 0.0, Draw = 0.0, Gpu = 0.0, Frames = TArray<float>()]() mutable
		{
			const double Now = FPlatformTime::Seconds();
			if (Last == 0) { Last = Now; return false; }
			Frames.Add((Now - Last) * 1000);
			Sum += Now - Last;
			Last = Now;
			Game += FPlatformTime::ToMilliseconds(GGameThreadTime);
			Draw += FPlatformTime::ToMilliseconds(GRenderThreadTime);
			Gpu += FPlatformTime::ToMilliseconds(RHIGetGPUFrameCycles());
			if (Sum < Length) { return false; }
			Frames.Sort();
			const int32 N = Frames.Num();
			UE_LOG(LogTemp, Display, TEXT("FIGHT %-6s frame %.1f ms  game %.1f  draw %.1f  gpu %.1f  p99 %.1f  worst %.1f  (%d frames, %d against %d)"), View, Sum * 1000 / N, Game / N, Draw / N, Gpu / N, Frames[N * 99 / 100], Frames.Last(), N, Count(false), Count(true));
			return true;
		}));
	};
	Do([] { FindShip()->GetController()->SetControlRotation((FindShip()->Rival->GetActorLocation() - FindShip()->GetActorLocation()).Rotation() + FRotator(-8, 12, 0)); });
	Do([] { for (int32 I = 0; I < 5; ++I) { FindShip()->LaunchDrones(); } });
	Until(this, TEXT("both sides out"), 70, [] { return Count(false) + Count(true) >= 56; });
	Do([] { FindShip()->OrderWings(flight::Mission::Strike); });
	Until(this, TEXT("first missile"), 90, [] { return bool(TActorIterator<AMissile>(FindShip()->GetWorld())); });
	Measure(TEXT("ship"), 10);
	Shot(TEXT("9_ship"));
	Do([]
	{
		// Behind the drone nearest to an enemy one, so that the fight fills the view.
		ADrone* Best = nullptr;
		double Closest = TNumericLimits<double>::Max();
		for (TActorIterator<ADrone> A(FindShip()->GetWorld()); A; ++A)
		{
			for (TActorIterator<ADrone> B(FindShip()->GetWorld()); B && !A->bHostile && A->IsAlive(); ++B)
			{
				const double D = FVector::Dist(A->GetActorLocation(), B->GetActorLocation());
				if (B->bHostile && B->IsAlive() && D < Closest) { Closest = D; Best = *A; }
			}
		}
		if (!Best) { return; }
		const FVector Ahead = Best->GetActorForwardVector();
		ACameraActor* Camera = FindShip()->GetWorld()->SpawnActor<ACameraActor>(Best->GetActorLocation() - Ahead * 9000 + FVector(0, 0, 2500), Ahead.Rotation());
		Camera->AttachToActor(Best, FAttachmentTransformRules::KeepWorldTransform);
		FindShip()->GetWorld()->GetFirstPlayerController()->SetViewTarget(Camera);
	});
	Shot(TEXT("9_fight_a"));
	Measure(TEXT("fight"), 10);
	Shot(TEXT("9_fight_b"));
	Do([] { FindShip()->GetWorld()->GetFirstPlayerController()->SetViewTarget(FindShip()); });
	Measure(TEXT("late"), 8);
	Shot(TEXT("9_late"));
	return true;
}

bool FOrdersTest::RunTest(const FString&)
{
	if (!TestNotNull("carrier possessed", FindShip()))
	{
		return false;
	}
	FindShip()->GetController()->SetIgnoreLookInput(true);
	const auto On = [](int32 Wing, bool bOut)
	{
		int32 N = 0;
		for (TActorIterator<ADrone> It(FindShip()->GetWorld()); It; ++It)
		{
			N += !It->bHostile && It->IsAlive() && It->GetWing() == Wing && bOut == (It->GetRole() != flight::Role::Form);
		}
		return N;
	};
	Do([] { FindShip()->StartWave(); for (int32 I = 0; I < 3; ++I) { FindShip()->LaunchDrones(); } });
	Until(this, TEXT("three wings airborne"), 10, [] { return Count(false) == 24; });
	ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(3));
	Do([] { FindShip()->Selected = 1; FindShip()->OrderWings(flight::Mission::Escort); FindShip()->Selected = 0; FindShip()->OrderWings(flight::Mission::Intercept); });
	Until(this, TEXT("the wing sent out goes at once"), 0.3f, [On] { return On(0, true) == 6; });
	Do([this, On] { TestEqual("nobody else does", On(1, true) + On(2, true), 0); });
	ADD_LATENT_AUTOMATION_COMMAND(FEngineWaitLatentCommand(4));
	Shot(TEXT("7_orders"));
	Until(this, TEXT("the free wing goes by itself later"), 60, [On] { return On(2, true) >= 6; });
	Do([this, On] { TestEqual("the escort holds", On(1, true), 0); });
	Do([] { FindShip()->Selected = 1; FindShip()->OrderWings(flight::Mission::Return); });
	Until(this, TEXT("the wing called back lands"), 40, [On] { return On(1, true) + On(1, false) == 0 && FindShip()->Stock >= 62; });
	return true;
}

bool FBattleTest::RunTest(const FString&)
{
	if (!TestNotNull("carrier possessed", FindShip()))
	{
		return false;
	}
	FindShip()->GetController()->SetIgnoreLookInput(true); // the real mouse must not move the test camera
	Do([] { FindShip()->StartWave(); for (int32 I = 0; I < 3; ++I) { FindShip()->LaunchDrones(); } });
	const TSharedRef<TSet<int32>> Seen = MakeShared<TSet<int32>>(); // role, plus 10 for hostile ones
	const auto Watch = [Seen]
	{
		for (TActorIterator<ADrone> It(FindShip()->GetWorld()); It; ++It)
		{
			Seen->Add(int32(It->GetRole()) + 10 * It->bHostile);
		}
		if (FindShip()->Battle->inbound()) { Seen->Add(100); }
	};
	FormedUp(this);
	Shot(TEXT("3_formation"));
	// Pairs that press and cover are how the rules fight, a network shares out the work as it likes.
	Until(this, TEXT("one presses while the other covers"), 60, [=] { Watch(); return Seen->Contains(int32(flight::Role::Engage)) && (FindShip()->Battle->team.net || Seen->Contains(int32(flight::Role::Cover))); });
	Shot(TEXT("4_battle"));
	Until(this, TEXT("wave destroyed"), 180, [=] { Watch(); return Count(true) == 0; });
	Do([=, this]
	{
		TestTrue("hostile escorts fight by the rules too", Seen->Contains(10 + int32(flight::Role::Spread)) || Seen->Contains(10 + int32(flight::Role::Engage)));
		TestTrue("hostiles fire missiles", Seen->Contains(100));
		TestTrue("the ship survives without a shield", FindShip()->Defense.Hull > 0);
		UE_LOG(LogTemp, Display, TEXT("BATTLE hull %.0f, drones left %d, kills %d"), FindShip()->Defense.Hull, Count(false) + FindShip()->Stock, FindShip()->Battle->kills);
	});
	return true;
}

#endif
