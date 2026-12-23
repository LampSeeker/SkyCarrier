using UnrealBuildTool;

public class SkyCarrierTarget : TargetRules
{
	public SkyCarrierTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Game;
		DefaultBuildSettings = BuildSettingsVersion.V7;
		IncludeOrderVersion = EngineIncludeOrderVersion.Unreal5_8;
		ExtraModuleNames.Add("SkyCarrier");
	}
}
