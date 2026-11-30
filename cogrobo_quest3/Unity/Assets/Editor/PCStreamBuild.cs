using System;
using System.IO;
using UnityEditor;
using UnityEditor.Build.Reporting;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class PCStreamBuild
{
    public static void Build()
    {
        var scene=EditorSceneManager.NewScene(NewSceneSetup.EmptyScene,NewSceneMode.Single);
        new GameObject("Computer robot-eye renderer").AddComponent<PCStreamRenderer>();
        EditorSceneManager.SaveScene(scene,"Assets/Quest/PCStream.unity");
        PlayerSettings.companyName="Cogrobo"; PlayerSettings.productName="TIAGo PC Stream";
        Directory.CreateDirectory("Builds/PCStream");
        var report=BuildPipeline.BuildPlayer(new[]{"Assets/Quest/PCStream.unity"},"Builds/PCStream/PCStream.x86_64",BuildTarget.StandaloneLinux64,BuildOptions.Development);
        if(report.summary.result!=BuildResult.Succeeded) throw new Exception("PC stream build failed");
        Debug.Log("PC_STREAM_BUILD_PASSED");
    }
}
