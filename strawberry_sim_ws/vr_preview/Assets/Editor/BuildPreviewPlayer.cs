using System;
using System.IO;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEngine;

public static class BuildPreviewPlayer
{
    [MenuItem("Strawberry/Build Linux desktop preview")]
    public static void Build()
    {
        string destination = Environment.GetEnvironmentVariable("STRAWBERRY_UNITY_BUILD");
        if (string.IsNullOrEmpty(destination)) destination = "Build/StrawberryPreview.x86_64";
        BuildAt(destination);
    }

    public static void BuildAt(string destination)
    {
        string directory = Path.GetDirectoryName(destination);
        if (!string.IsNullOrEmpty(directory)) Directory.CreateDirectory(directory);
        if (!File.Exists("Assets/Scenes/GreenhousePreview.unity")) throw new Exception("GreenhousePreview.unity is missing.");
        BuildReport report = BuildPipeline.BuildPlayer(new[] { "Assets/Scenes/GreenhousePreview.unity" },
            destination, BuildTarget.StandaloneLinux64, BuildOptions.None);
        if (report.summary.result != BuildResult.Succeeded)
            throw new Exception("Desktop preview build failed: " + report.summary.result);
        Debug.Log("Built desktop preview: " + destination);
    }
}
