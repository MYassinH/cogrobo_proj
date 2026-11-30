using System;
using System.IO;
using UnityEditor;
using UnityEngine;

public static class HemisphereIntegrationChecks
{
    private static void Require(bool condition,string message)
    { if(!condition)throw new Exception(message); }

    public static void Run()
    {
        var root=new GameObject("Hemisphere validation");
        try
        {
            var view=root.AddComponent<FlowerHemisphereView>();
            view.Display(Vector3.zero,Vector3.up,.04f,false);
            Require(!root.activeSelf,"Constraint visible before successful approach");
            Vector3 center=new Vector3(.2f,.7f,-.1f);
            foreach(Vector3 normal in new[]{Vector3.up,Vector3.right,new Vector3(.6f,.8f,0f)})
            {
                view.Display(center,normal,.04f,true);
                Require(root.activeSelf,"Prepared hemisphere did not become visible");
                Mesh mesh=root.GetComponent<MeshFilter>().sharedMesh;
                foreach(Vector3 v in mesh.vertices)
                {
                    Vector3 d=root.transform.TransformPoint(v)-center;
                    Require(Mathf.Abs(d.magnitude-.04f)<.00001f,"Sphere diameter is not twice the 40 mm blossom diameter");
                    Require(Vector3.Dot(d,normal)>=-.000001f,"Constraint extends behind the flower surface");
                }
                Require(root.GetComponentsInChildren<LineRenderer>().Length==18,"Hemisphere grid is incomplete");
            }
            view.Display(center,Vector3.up,.04f,false);
            Require(!root.activeSelf,"Stale or disabled workspace stayed visible");
            CheckPixels(view);
            Debug.Log("HEMISPHERE_VISUAL_CHECKS_PASSED: size, outward half, rotated normals, visibility and wire grid.");
        }
        finally{UnityEngine.Object.DestroyImmediate(root);}
    }

    public static void Build()
    {
        Run();BuildPreviewPlayer.Build();
    }

    private static void CheckPixels(FlowerHemisphereView view)
    {
        GameObject box=GameObject.CreatePrimitive(PrimitiveType.Cube);
        box.transform.position=new Vector3(0,.02f,.5f);box.transform.localScale=new Vector3(.12f,.12f,.05f);
        GameObject cameraObject=new GameObject("Hemisphere pixel check camera");
        Camera camera=cameraObject.AddComponent<Camera>();camera.transform.position=new Vector3(0,.02f,0);
        camera.orthographic=true;camera.orthographicSize=.06f;
        camera.clearFlags=CameraClearFlags.SolidColor;camera.backgroundColor=Color.black;
        view.Display(new Vector3(0,0,1),Vector3.up,.04f,true);
        RenderTexture render=new RenderTexture(256,256,24);camera.targetTexture=render;camera.Render();
        RenderTexture.active=render;Texture2D pixels=new Texture2D(256,256,TextureFormat.RGB24,false);
        pixels.ReadPixels(new Rect(0,0,256,256),0,0);pixels.Apply();
        int cyan=0;
        foreach(Color color in pixels.GetPixels())if(color.g>.8f&&color.b>.8f&&color.r<.3f)cyan++;
        string path=Environment.GetEnvironmentVariable("STRAWBERRY_HEMISPHERE_CHECK_IMAGE");
        if(!string.IsNullOrEmpty(path))File.WriteAllBytes(path,pixels.EncodeToPNG());
        RenderTexture.active=null;camera.targetTexture=null;
        UnityEngine.Object.DestroyImmediate(cameraObject);UnityEngine.Object.DestroyImmediate(box);
        UnityEngine.Object.DestroyImmediate(pixels);UnityEngine.Object.DestroyImmediate(render);
        view.Display(Vector3.zero,Vector3.up,.04f,false);
        Require(cyan>100,"Hemisphere grid is hidden behind the robot or has invisible line widths: "+cyan);
        Require(cyan<9000,"Hemisphere grid is too thick to see the flower: "+cyan);
        Debug.Log("HEMISPHERE_PIXEL_CHECK_PASSED: readable grid through obstruction, cyan pixels="+cyan);
    }
}
