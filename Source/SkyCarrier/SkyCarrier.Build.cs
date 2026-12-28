using UnrealBuildTool;

public class SkyCarrier : ModuleRules
{
	public SkyCarrier(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		PublicDependencyModuleNames.AddRange(new[] { "Core", "CoreUObject", "Engine", "InputCore" });
		PrivateDependencyModuleNames.AddRange(new[] { "CesiumRuntime", "Eigen", "Niagara", "RenderCore", "RHI", "Slate", "SlateCore" });
		PrivateIncludePaths.Add(System.IO.Path.GetFullPath(System.IO.Path.Combine(ModuleDirectory, "../ThirdParty/guidance"))); // TargetInEKF
		PublicSystemIncludePaths.Add(System.IO.Path.GetFullPath(System.IO.Path.Combine(ModuleDirectory, "../ThirdParty/entt")));
	}
}
