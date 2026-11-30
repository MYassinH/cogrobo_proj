using System;
using System.IO;
using UnityEditor;
using UnityEditor.Build;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEngine;
using UnityEngine.Rendering;
using UnityEngine.XR.Management;
using UnityEditor.XR.Management;
using UnityEditor.XR.Management.Metadata;
using UnityEngine.XR.OpenXR;

public static class QuestClientBuild
{
    const string Scene = "Assets/Streaming/QuestStream.unity";
    [MenuItem("Quest companion/Prepare Android settings")]
    public static void Prepare()
    {
        var scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        new GameObject("Quest robot-eye companion").AddComponent<QuestStreamViewer>();
        EditorSceneManager.SaveScene(scene, Scene);
        EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene(Scene,true) };
        PlayerSettings.companyName = "Cogrobo";
        PlayerSettings.productName = "TIAGo Quest Stream";
        PlayerSettings.bundleVersion="2.3"; PlayerSettings.Android.bundleVersionCode=5;
        PlayerSettings.SetApplicationIdentifier(NamedBuildTarget.Android, "org.cogrobo.quest3roboteye");
        PlayerSettings.SetScriptingBackend(NamedBuildTarget.Android, ScriptingImplementation.IL2CPP);
        PlayerSettings.Android.targetArchitectures = AndroidArchitecture.ARM64;
        PlayerSettings.Android.minSdkVersion = AndroidSdkVersions.AndroidApiLevel32;
        PlayerSettings.Android.targetSdkVersion = AndroidSdkVersions.AndroidApiLevel35;
        PlayerSettings.Android.forceInternetPermission = true;
        PlayerSettings.SetUseDefaultGraphicsAPIs(BuildTarget.Android, false);
        PlayerSettings.SetGraphicsAPIs(BuildTarget.Android, new[] { GraphicsDeviceType.Vulkan });
        PlayerSettings.defaultInterfaceOrientation = UIOrientation.LandscapeLeft;
        PlayerSettings.runInBackground = false;
        QualitySettings.vSyncCount = 0;
        QualitySettings.antiAliasing = 2;
        QualitySettings.shadows = ShadowQuality.Disable;
        XRGeneralSettingsPerBuildTarget settings;
        if (!EditorBuildSettings.TryGetConfigObject(XRGeneralSettings.k_SettingsKey, out settings))
        {
            Directory.CreateDirectory("Assets/XR");
            settings = AssetDatabase.LoadAssetAtPath<XRGeneralSettingsPerBuildTarget>("Assets/XR/XRGeneralSettings.asset");
            if (settings == null)
            {
                settings = ScriptableObject.CreateInstance<XRGeneralSettingsPerBuildTarget>();
                AssetDatabase.CreateAsset(settings, "Assets/XR/XRGeneralSettings.asset");
            }
            EditorBuildSettings.AddConfigObject(XRGeneralSettings.k_SettingsKey, settings, true);
        }
        var general = settings.SettingsForBuildTarget(BuildTargetGroup.Android);
        if (general == null)
        {
            general = ScriptableObject.CreateInstance<XRGeneralSettings>();
            settings.SetSettingsForBuildTarget(BuildTargetGroup.Android, general);
            AssetDatabase.AddObjectToAsset(general, settings);
        }
        if (general.Manager == null)
        {
            general.Manager = ScriptableObject.CreateInstance<XRManagerSettings>();
            AssetDatabase.AddObjectToAsset(general.Manager, settings);
        }
        general.InitManagerOnStart = true;
        if (!XRPackageMetadataStore.AssignLoader(general.Manager, "UnityEngine.XR.OpenXR.OpenXRLoader", BuildTargetGroup.Android))
            throw new Exception("OpenXR loader assignment failed");
        AssetDatabase.SaveAssets();
        // The upstream desktop settings contain an old dangling OpenXR asset reference.
        // Register this companion's actual generated asset instead.
        string[] candidates = AssetDatabase.FindAssets("t:OpenXRPackageSettings");
        if (candidates.Length > 0)
            EditorBuildSettings.AddConfigObject("com.unity.xr.openxr.settings4",
                AssetDatabase.LoadAssetAtPath<UnityEngine.Object>(AssetDatabase.GUIDToAssetPath(candidates[0])), true);
        OpenXRSettings openxr = OpenXRSettings.GetSettingsForBuildTargetGroup(BuildTargetGroup.Android);
        Debug.Log("ANDROID_SUPPORTED=" + BuildPipeline.IsBuildTargetSupported(BuildTargetGroup.Android,BuildTarget.Android));
        if (openxr == null) throw new Exception("Matching Android Build Support must be installed before preparing OpenXR settings.");
        UnityEditor.XR.OpenXR.Features.FeatureHelpers.RefreshFeatures(BuildTargetGroup.Android);
        foreach (var feature in openxr.GetFeatures<UnityEngine.XR.OpenXR.Features.OpenXRFeature>())
            if (feature != null && (feature.GetType().Name == "MetaQuestFeature" || feature.GetType().Name == "OculusTouchControllerProfile" || feature.GetType().Name == "MetaQuestTouchPlusControllerProfile"))
            {
                feature.enabled = true;
                if (feature.GetType().Name == "MetaQuestFeature")
                {
                    var serialized = new SerializedObject(feature);
                    var devices = serialized.FindProperty("targetDevices");
                    for (int i=0; i<devices.arraySize; i++)
                    {
                        var device = devices.GetArrayElementAtIndex(i);
                        device.FindPropertyRelative("enabled").boolValue = device.FindPropertyRelative("manifestName").stringValue == "eureka";
                    }
                    serialized.ApplyModifiedPropertiesWithoutUndo();
                }
            }
        openxr.renderMode = OpenXRSettings.RenderMode.SinglePassInstanced;
        EditorUtility.SetDirty(openxr);
        EditorUtility.SetDirty(settings);
        EditorUtility.SetDirty(general);
        EditorUtility.SetDirty(general.Manager);
        AssetDatabase.SaveAssets();
        Debug.Log("QUEST_PREPARATION_PASSED: separate Android ARM64 IL2CPP/Vulkan/OpenXR project; original untouched");
    }
    public static void BuildDesktop()
    {
        Prepare();
        BuildAt("Builds/Rehearsal/QuestRehearsal.x86_64", BuildTarget.StandaloneLinux64);
    }
    public static void BuildAndroid()
    {
        QuestInputChecks.Run();
        Prepare();
        BuildAt("Builds/QuestRobotEye.apk", BuildTarget.Android);
    }
    static void BuildAt(string path, BuildTarget target)
    {
        Directory.CreateDirectory(Path.GetDirectoryName(path));
        BuildReport report = BuildPipeline.BuildPlayer(new[] { Scene }, path, target, BuildOptions.Development);
        if (report.summary.result != BuildResult.Succeeded) throw new Exception("Build failed: " + report.summary.result);
        Debug.Log("QUEST_BUILD_PASSED: " + path);
    }
}
