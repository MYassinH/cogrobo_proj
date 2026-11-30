using UnityEngine;
using UnityEngine.Rendering;

// This is part of the shared PC scene, so Quest sees the same constraint.
public sealed class FlowerHemisphereView : MonoBehaviour
{
    private Mesh surface;
    private Material fill,wire;

    public static Mesh BuildMesh(int rings=12,int segments=48)
    {
        var vertices=new Vector3[(rings+1)*(segments+1)];
        var normals=new Vector3[vertices.Length];
        for(int i=0;i<=rings;i++)
        {
            float theta=.5f*Mathf.PI*i/rings;
            for(int j=0;j<=segments;j++)
            {
                float phi=2f*Mathf.PI*j/segments;
                Vector3 p=new Vector3(Mathf.Sin(theta)*Mathf.Cos(phi),Mathf.Cos(theta),Mathf.Sin(theta)*Mathf.Sin(phi));
                vertices[i*(segments+1)+j]=p;normals[i*(segments+1)+j]=p;
            }
        }
        var triangles=new int[rings*segments*12];int k=0;
        for(int i=0;i<rings;i++)for(int j=0;j<segments;j++)
        {
            int a=i*(segments+1)+j,b=a+1,c=a+segments+1,d=c+1;
            int[] face={a,c,b,b,c,d,b,c,a,d,c,b};
            foreach(int index in face)triangles[k++]=index;
        }
        var mesh=new Mesh{name="Flower outward hemisphere"};
        mesh.vertices=vertices;mesh.normals=normals;mesh.triangles=triangles;mesh.RecalculateBounds();
        return mesh;
    }

    private void Build()
    {
        Shader shader=Resources.Load<Shader>("GuidanceOverlay");
        if(shader==null)shader=Shader.Find("Sprites/Default");
        if(shader==null)shader=Shader.Find("Standard");
        fill=new Material(shader){name="Hemisphere translucent boundary",color=new Color(.1f,.85f,1f,.04f)};
        wire=new Material(shader){name="Hemisphere boundary grid",color=new Color(.1f,.85f,1f,.85f)};
        surface=BuildMesh();gameObject.AddComponent<MeshFilter>().sharedMesh=surface;
        MeshRenderer renderer=gameObject.AddComponent<MeshRenderer>();renderer.sharedMaterial=fill;
        renderer.shadowCastingMode=ShadowCastingMode.Off;renderer.receiveShadows=false;
        for(int ring=1;ring<=6;ring++)
        {
            float theta=.5f*Mathf.PI*ring/6f;
            var points=new Vector3[65];
            for(int j=0;j<points.Length;j++)
            {
                float phi=2f*Mathf.PI*j/(points.Length-1);
                points[j]=new Vector3(Mathf.Sin(theta)*Mathf.Cos(phi),Mathf.Cos(theta),Mathf.Sin(theta)*Mathf.Sin(phi));
            }
            AddLine("Latitude",points);
        }
        for(int meridian=0;meridian<12;meridian++)
        {
            float phi=2f*Mathf.PI*meridian/12f;var points=new Vector3[33];
            for(int j=0;j<points.Length;j++)
            {
                float theta=.5f*Mathf.PI*j/(points.Length-1);
                points[j]=new Vector3(Mathf.Sin(theta)*Mathf.Cos(phi),Mathf.Cos(theta),Mathf.Sin(theta)*Mathf.Sin(phi));
            }
            AddLine("Meridian",points);
        }
    }

    private void AddLine(string label,Vector3[] points)
    {
        var child=new GameObject(label);child.transform.SetParent(transform,false);
        LineRenderer line=child.AddComponent<LineRenderer>();line.sharedMaterial=wire;
        line.useWorldSpace=false;line.positionCount=points.Length;line.SetPositions(points);
        line.startWidth=line.endWidth=.0005f;
        line.shadowCastingMode=ShadowCastingMode.Off;line.receiveShadows=false;
    }

    public void Display(Vector3 center,Vector3 normal,float radius,bool visible)
    {
        visible=visible && radius>.002f && radius<=.20f && normal.sqrMagnitude>.9f;
        if(visible && surface==null)Build();
        if(visible)
        {
            transform.position=center;transform.rotation=Quaternion.FromToRotation(Vector3.up,normal.normalized);
            transform.localScale=Vector3.one*radius;
        }
        gameObject.SetActive(visible);
    }

    private void OnDestroy()
    {
        if(Application.isPlaying){Destroy(surface);Destroy(fill);Destroy(wire);}
        else {DestroyImmediate(surface);DestroyImmediate(fill);DestroyImmediate(wire);}
    }
}
