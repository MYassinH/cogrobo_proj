using System;
using System.IO;
using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

// sim.sh unity requests this even when the project is already open.
[InitializeOnLoad]
public static class StartLivePreview
{
    private const string ScenePath = "Assets/Scenes/GreenhousePreview.unity";
    [Serializable] private sealed class BuildResult { public string token, error; public bool success; }
    static StartLivePreview() { EditorApplication.update += CheckRequest; }
    private static void CheckRequest()
    {
        if (EditorApplication.isCompiling || EditorApplication.isUpdating || EditorApplication.isPlayingOrWillChangePlaymode && !EditorApplication.isPlaying) return;
        string run = Path.GetFullPath(Path.Combine(Application.dataPath, "../../run"));
        string stop = Path.Combine(run, "unity-stop.request");
        if (File.Exists(stop))
        {
            if (EditorApplication.isPlaying) { EditorApplication.isPlaying = false; return; }
            File.Delete(stop);
        }
        string build = Path.Combine(run, "unity-build.request");
        if (File.Exists(build))
        {
            if (EditorApplication.isPlaying) { EditorApplication.isPlaying = false; return; }
            string token = File.ReadAllText(build);
            var result = new BuildResult { token = token };
            try
            {
                BuildPreviewPlayer.BuildAt(Path.Combine(run, "unity-player/StrawberryPreview.x86_64"));
                result.success = true;
            }
            catch (Exception error) { result.error = error.ToString(); Debug.LogException(error); }
            File.WriteAllText(Path.Combine(run, "unity-build.result.json"), JsonUtility.ToJson(result));
            File.Delete(build);
            return;
        }
        string request = Path.Combine(run, "unity-play.request");
        if (!File.Exists(request)) return;
        if (EditorApplication.isPlaying)
        {
            File.Delete(request);
            return;
        }
        var current = UnityEngine.SceneManagement.SceneManager.GetActiveScene();
        if (current.isDirty)
        {
            File.Delete(request);
            Debug.LogError("Save your scene changes, then run ./sim.sh unity again to start the live preview.");
            return;
        }
        EditorSceneManager.OpenScene(ScenePath);
        File.Delete(request);
        EditorApplication.isPlaying = true;
        Debug.Log("Live greenhouse preview started. C: robot controls; R: robot-eye view.");
    }
}
