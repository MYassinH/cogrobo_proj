using UnityEditor;
using UnityEditor.SceneManagement;
using UnityEngine;

public static class CreatePreviewScene
{
    [MenuItem("Strawberry/Build desktop preview scene")]
    public static void Build()
    {
        UnityEngine.SceneManagement.Scene scene = EditorSceneManager.NewScene(NewSceneSetup.EmptyScene, NewSceneMode.Single);
        new GameObject("Greenhouse preview").AddComponent<GreenhousePreview>();
        System.IO.Directory.CreateDirectory("Assets/Scenes");
        EditorSceneManager.SaveScene(scene, "Assets/Scenes/GreenhousePreview.unity");
        EditorBuildSettings.scenes = new[] { new EditorBuildSettingsScene("Assets/Scenes/GreenhousePreview.unity", true) };
        Debug.Log("Created Assets/Scenes/GreenhousePreview.unity. Press Play, then start ./sim.sh vr-bridge.");
    }
}
