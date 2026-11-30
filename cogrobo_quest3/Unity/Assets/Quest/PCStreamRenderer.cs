using System;
using System.IO;
using UnityEngine;

// All greenhouse geometry and robot-eye rendering remain on this computer.
[DefaultExecutionOrder(1000)]
public sealed class PCStreamRenderer : MonoBehaviour
{
    [RuntimeInitializeOnLoadMethod(RuntimeInitializeLoadType.AfterSceneLoad)]
    static void AttachToDesktop()
    {
        if(Environment.GetEnvironmentVariable("COGROBO_QUEST_STREAM")!="1") return;
        var preview=UnityEngine.Object.FindFirstObjectByType<GreenhousePreview>();
        if(preview!=null && preview.GetComponent<PCStreamRenderer>()==null)
            preview.gameObject.AddComponent<PCStreamRenderer>();
    }
    [Serializable] class State { public int version, sequence; public bool fresh,headControlActive,headControlAvailable; public string mode,reason; }
    [Serializable] class Video
    {
        public string type = "video", jpeg;
        public int version = 1, sequence, width = EyeSize*2, height = EyeSize;
    }
    GreenhousePreview world;
    QuestConnection connection;
    Camera left, right;
    TextMesh leftStatus,rightStatus;
    RenderTexture leftImage, rightImage;
    Texture2D stereo;
    readonly Video packet = new Video();
    float receivedAt=-100, nextFrame,metricsAt;
    int metricsFrames;
    State currentState;
    [Serializable] class StreamSettings { public float fps=20,textSize=.006f; public int jpegQuality=65; }
    StreamSettings settings=new StreamSettings();
    float nextSettingsCheck;
    bool fresh, logged;
    int generation, stateSequence=-1;
    bool matchedDesktopCamera;
    public const int EyeSize = 480;

    void Awake()
    {
        Application.runInBackground=true; Application.targetFrameRate=60; QualitySettings.vSyncCount=0;
        world=UnityEngine.Object.FindFirstObjectByType<GreenhousePreview>();
        if(world==null)
        {
            Debug.LogError("Quest capture requires the running PC simulation scene.");
            enabled=false;
            return;
        }
        Debug.Log("QUEST_CAPTURE_SOURCE: shared PC simulation scene and robot-eye camera");
        left=MakeEye("Left robot camera"); right=MakeEye("Right robot camera");
        left.cullingMask=~(1<<31); right.cullingMask=~(1<<30);
        leftStatus=MakeStatus(left,30);rightStatus=MakeStatus(right,31);
        leftImage=new RenderTexture(EyeSize,EyeSize,24,RenderTextureFormat.ARGB32);
        rightImage=new RenderTexture(EyeSize,EyeSize,24,RenderTextureFormat.ARGB32);
        left.targetTexture=leftImage; right.targetTexture=rightImage;
        stereo=new Texture2D(EyeSize*2,EyeSize,TextureFormat.RGB24,false);
        string path=Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.UserProfile),".config/cogrobo-quest3/quest-connection.json");
        connection=new QuestConnection(JsonUtility.FromJson<QuestPairing>(File.ReadAllText(path)),"renderer");
        connection.Start();
        metricsAt=Time.realtimeSinceStartup;
    }
    TextMesh MakeStatus(Camera camera,int layer)
    {
        GameObject background=GameObject.CreatePrimitive(PrimitiveType.Quad);
        Destroy(background.GetComponent<Collider>());background.layer=layer;
        background.transform.SetParent(camera.transform,false);
        background.transform.localPosition=new Vector3(0,.08f,.552f);
        background.transform.localScale=new Vector3(.88f,.16f,1);
        background.GetComponent<Renderer>().material=new Material(Shader.Find("Unlit/Color")??Shader.Find("Standard")){color=Color.black};
        GameObject label=new GameObject("Video status");label.layer=layer;
        label.transform.SetParent(camera.transform,false);
        label.transform.localPosition=new Vector3(-.42f,.14f,.55f);
        TextMesh text=label.AddComponent<TextMesh>();
        text.font=Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");text.fontSize=64;text.characterSize=.006f;
        text.anchor=TextAnchor.UpperLeft;text.color=Color.yellow;
        text.GetComponent<Renderer>().material=text.font.material;
        return text;
    }
    Camera MakeEye(string name)
    {
        Camera camera=new GameObject(name).AddComponent<Camera>();
        camera.enabled=false; camera.nearClipPlane=.025f; camera.farClipPlane=40;
        camera.fieldOfView=90; camera.aspect=1; camera.stereoTargetEye=StereoTargetEyeMask.None;
        camera.backgroundColor=new Color(.28f,.35f,.4f); camera.clearFlags=CameraClearFlags.SolidColor;
        return camera;
    }
    void LateUpdate()
    {
        if(!matchedDesktopCamera && Camera.main!=null)
        {
            left.fieldOfView=right.fieldOfView=Camera.main.fieldOfView;
            Camera.main.cullingMask&=~((1<<30)|(1<<31));
            matchedDesktopCamera=true;
        }
        if(Time.realtimeSinceStartup>=nextSettingsCheck)
        {
            nextSettingsCheck=Time.realtimeSinceStartup+2;
            string config=Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.UserProfile),".config/cogrobo-quest3/video-settings.json");
            if(File.Exists(config))
            {
                try { settings=JsonUtility.FromJson<StreamSettings>(File.ReadAllText(config)); } catch(Exception) {}
            }
            settings.fps=Mathf.Clamp(settings.fps,5,30);settings.textSize=Mathf.Clamp(settings.textSize,.002f,.012f);settings.jpegQuality=Mathf.Clamp(settings.jpegQuality,40,85);
            leftStatus.characterSize=rightStatus.characterSize=settings.textSize;
        }
        if(generation!=connection.Generation) { generation=connection.Generation; stateSequence=-1; fresh=false; }
        string json=connection.TakeState();
        if(json!=null)
        {
            State state=JsonUtility.FromJson<State>(json);
            if(state.version==1 && state.sequence>stateSequence)
            {
                stateSequence=state.sequence; fresh=state.fresh; receivedAt=Time.realtimeSinceStartup;currentState=state;
                // The desktop viewer already applies its complete live state,
                // including flowers and guidance. Never overwrite that scene
                // with the head bridge's smaller transform-only snapshot.
            }
        }
        if(Time.realtimeSinceStartup<nextFrame) return;
        if(!world.TryGetQuestCamera(out Vector3 position,out Quaternion rotation)) return;
        float now=Time.realtimeSinceStartup;
        nextFrame=Mathf.Max(nextFrame+1/settings.fps,now+.005f);
        bool stateFresh=world.QuestRobotStateFresh;
        string mode=currentState!=null&&!string.IsNullOrEmpty(currentState.mode)?currentState.mode.ToUpperInvariant():"CONNECTING";
        string headStatus=currentState!=null&&currentState.headControlActive?"Head ON":
            currentState!=null&&currentState.mode!="manual"?"Head control: Manual mode only":
            currentState!=null&&currentState.reason=="Release enable before re-enabling"?"Release grip, then hold again":"Head OFF - hold right grip";
        string statusText=(stateFresh?"LIVE PC VIDEO":"ROBOT DATA STALE")+" | "+mode+" | "+now.ToString("F1")+"s"
            +"\n"+headStatus;
        leftStatus.text=rightStatus.text=statusText;
        Vector3 offset=rotation*Vector3.right*.032f;
        left.transform.SetPositionAndRotation(position-offset,rotation);
        right.transform.SetPositionAndRotation(position+offset,rotation);
        left.Render(); right.Render();
        RenderTexture previous=RenderTexture.active;
        RenderTexture.active=leftImage; stereo.ReadPixels(new Rect(0,0,EyeSize,EyeSize),0,0,false);
        RenderTexture.active=rightImage; stereo.ReadPixels(new Rect(0,0,EyeSize,EyeSize),EyeSize,0,false);
        RenderTexture.active=previous;
        stereo.Apply(false,false);
        packet.jpeg=Convert.ToBase64String(stereo.EncodeToJPG(settings.jpegQuality)); packet.sequence++;
        connection.SetCommand(JsonUtility.ToJson(packet));
        metricsFrames++;
        if(now-metricsAt>=5) {Debug.Log("PC_VIDEO_METRICS: fps="+(metricsFrames/(now-metricsAt)).ToString("F1")+"; size="+packet.width+"x"+packet.height);metricsFrames=0;metricsAt=now;}
        if(!logged)
        {
            logged=true;
            Debug.Log("PC_ROBOT_CAMERA_STREAM_STARTED: world camera position="+position.ToString("F3")+"; stereo="+packet.width+"x"+packet.height+"; source=PC Unity renderer");
        }
    }
    void OnDestroy()
    {
        connection?.Dispose();
        if(leftImage!=null) leftImage.Release(); if(rightImage!=null) rightImage.Release();
    }
}
