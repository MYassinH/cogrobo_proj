using System;
using System.IO;
using System.Reflection;
using UnityEditor;
using UnityEngine;

public static class GuidanceRenderChecks
{
    // Render the real normal line behind an opaque obstruction. Activation-only
    // checks miss depth occlusion, shader stripping and tiny effective line widths.
    public static void Check()
    {
        const BindingFlags hidden = BindingFlags.Instance | BindingFlags.NonPublic;
        GameObject root = new GameObject("Guidance pixel checks"); root.SetActive(false);
        GreenhousePreview preview = root.AddComponent<GreenhousePreview>();
        Type type = typeof(GreenhousePreview);
        Type scene = type.GetNestedType("SceneData",BindingFlags.NonPublic);
        Type packet = type.GetNestedType("StatePacket",BindingFlags.NonPublic);
        type.GetField("scene",hidden).SetValue(preview,JsonUtility.FromJson("{\"flowers\":[]}",scene));
        preview.showFlowerTargets = true;
        string json = "{\"vision\":true,\"flowers\":[],\"motion\":{\"phase\":\"ready\",\"tipPosition\":[3,0.1,0]," +
            "\"target\":{\"id\":7,\"locked\":true,\"position\":[3,0,0],\"standoff\":[3,-0.15,0]}}}";
        type.GetMethod("ApplyFlowers",hidden).Invoke(preview,new[]{JsonUtility.FromJson(json,packet)});
        LineRenderer normal=(LineRenderer)type.GetField("approachLine",hidden).GetValue(preview);
        LineRenderer connector=(LineRenderer)type.GetField("connectorLine",hidden).GetValue(preview);
        connector.enabled=false;
        GameObject obstruction=GameObject.CreatePrimitive(PrimitiveType.Cube);
        obstruction.transform.position=new Vector3(.075f,0,2);
        obstruction.transform.localScale=new Vector3(.25f,.1f,.2f);
        GameObject cameraObject=new GameObject("Guidance check camera");
        Camera camera=cameraObject.AddComponent<Camera>();camera.transform.position=new Vector3(.075f,0,0);
        camera.orthographic=true;camera.orthographicSize=.12f;
        camera.clearFlags=CameraClearFlags.SolidColor;camera.backgroundColor=Color.black;
        RenderTexture render=new RenderTexture(256,256,24);camera.targetTexture=render;camera.Render();
        RenderTexture.active=render;
        Texture2D pixels=new Texture2D(256,256,TextureFormat.RGB24,false);
        pixels.ReadPixels(new Rect(0,0,256,256),0,0);pixels.Apply();
        int green=0;
        for(int x=110;x<146;x++) for(int y=124;y<132;y++)
        { Color c=pixels.GetPixel(x,y);if(c.g>.6f && c.r<.3f && c.b>.1f)green++; }
        string path=Path.GetFullPath(Path.Combine(Application.dataPath,"../../run/assisted-guidance-render.png"));
        File.WriteAllBytes(path,pixels.EncodeToPNG());
        RenderTexture.active=null;camera.targetTexture=null;
        UnityEngine.Object.DestroyImmediate(cameraObject);UnityEngine.Object.DestroyImmediate(obstruction);
        UnityEngine.Object.DestroyImmediate(normal.gameObject);UnityEngine.Object.DestroyImmediate(connector.gameObject);
        UnityEngine.Object.DestroyImmediate((GameObject)type.GetField("cursorMarker",hidden).GetValue(preview));
        UnityEngine.Object.DestroyImmediate(root);UnityEngine.Object.DestroyImmediate(pixels);UnityEngine.Object.DestroyImmediate(render);
        if(green<20)throw new Exception("Normal guide was not visible through the obstruction: green pixels="+green);
        Debug.Log("GUIDANCE_RENDER_CHECK_PASSED: visible normal through opaque obstacle, green pixels="+green);
    }
}
