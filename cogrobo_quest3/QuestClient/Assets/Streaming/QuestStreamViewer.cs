using System;
using System.IO;
using UnityEngine;
using UnityEngine.XR;

// Thin headset client: display PC-rendered pixels and return head input. No world or robot assets.
public sealed class QuestStreamViewer : MonoBehaviour
{
    [Serializable] class State { public int version,sequence; public bool fresh,videoFresh,headControlAvailable,headControlActive; public string mode,reason; }
    [Serializable] class Video { public int version,sequence,width,height; public string jpeg; }
    [Serializable] class Head
    {
        public string type="head"; public int sequence,stateSequence; public bool enabled,tracked;
        public float yaw,pitch;
    }
    QuestConnection network;
    QuestTrackingInput input;
    readonly Head command=new Head();
    State state;
    Texture2D videoTexture;
    Renderer screen;
    TextMesh label;
    Camera eye;
    readonly QuestHeadAngles headAngles=new QuestHeadAngles();
    bool calibrated,requireRelease=true,focused=true,paused,previousRecenter,previousGrip,loggedVideo;
    int generation,lastVideo=-1;
    string previousMode="",previousDiagnostics="";
    float stateAt=-100,videoAt=-100,nextSend,nextDiagnostics;
    float videoMetricsAt;
    int decodedFrames;
    void Awake()
    {
        Application.runInBackground=true; Application.targetFrameRate=72;
        input=new QuestTrackingInput();
        GameObject camera=new GameObject("Quest video-viewing eyes"); camera.tag="MainCamera";
        eye=camera.AddComponent<Camera>(); eye.nearClipPlane=.02f; eye.farClipPlane=5;
        eye.clearFlags=CameraClearFlags.SolidColor; eye.backgroundColor=Color.black;
        XRDevice.DisableAutoXRCameraTracking(eye,true);
        camera.AddComponent<AudioListener>();
        GameObject panel=GameObject.CreatePrimitive(PrimitiveType.Quad);
        Destroy(panel.GetComponent<Collider>()); panel.name="PC-rendered stereo video only";
        panel.transform.SetParent(camera.transform,false); panel.transform.localPosition=new Vector3(0,0,1);
        panel.transform.localScale=new Vector3(2,2,1);
        screen=panel.GetComponent<Renderer>(); screen.material=new Material(Resources.Load<Shader>("QuestStereoStream"));
        videoTexture=new Texture2D(2,2,TextureFormat.RGB24,false); screen.material.mainTexture=videoTexture;
        GameObject text=new GameObject("Stream connection status"); text.transform.SetParent(camera.transform,false);
        text.transform.localPosition=new Vector3(-.30f,-.06f,.60f); text.transform.localScale=Vector3.one*.003f;
        label=text.AddComponent<TextMesh>(); label.font=Resources.GetBuiltinResource<Font>("LegacyRuntime.ttf");
        label.GetComponent<Renderer>().material=label.font.material; label.fontSize=32; label.anchor=TextAnchor.UpperLeft;
        string path=Path.Combine(Application.persistentDataPath,"quest-connection.json");
        if(!File.Exists(path)) { label.text="Pairing file required"; enabled=false; return; }
        network=new QuestConnection(JsonUtility.FromJson<QuestPairing>(File.ReadAllText(path)),"headset");
        network.Start(); Application.onBeforeRender+=ApplyTracking;
    }
    void Update()
    {
        if(generation!=network.Generation) { generation=network.Generation; state=null; calibrated=false; requireRelease=true; lastVideo=-1; videoAt=-100; }
        string json=network.TakeState();
        if(json!=null) { State received=JsonUtility.FromJson<State>(json); if(received.version==1 && (state==null||received.sequence>state.sequence)) {state=received;stateAt=Time.realtimeSinceStartup;} }
        json=network.TakeVideo();
        if(json!=null)
        {
            Video frame=JsonUtility.FromJson<Video>(json);
            if(frame.version==1 && frame.sequence>lastVideo && frame.width>=4 && frame.width<=2048 && frame.height>0 && frame.height<=1024)
            {
                byte[] bytes=Convert.FromBase64String(frame.jpeg);
                if(videoTexture.LoadImage(bytes,false))
                {
                    lastVideo=frame.sequence;videoAt=Time.realtimeSinceStartup;
                    decodedFrames++;
                    if(!loggedVideo) { loggedVideo=true;Debug.Log("QUEST_PC_VIDEO_RECEIVED: "+frame.width+"x"+frame.height+"; headset renders no simulation geometry"); }
                }
            }
        }
        bool pose=input.Read(out Vector3 position,out Quaternion rotation);
        bool presence=input.PresenceKnown && input.Present;
        bool tracked=pose && presence && focused && !paused;
        bool videoLive=Time.realtimeSinceStartup-videoAt<.75f;
        bool fresh=state!=null && state.fresh && state.videoFresh && Time.realtimeSinceStartup-stateAt<.5f && videoLive;
        bool manual=fresh && state.mode=="manual";
        bool grip=input.Grip,recenter=input.Recenter;
        if(!manual||previousMode!=(state==null?"":state.mode)||!tracked) requireRelease=true;
        if(!grip&&manual&&tracked) requireRelease=false;
        if(tracked && (!calibrated || (recenter&&!previousRecenter))) { headAngles.Calibrate(rotation);calibrated=true;requireRelease=true; }
        // Each deliberate grip press starts from the current HMD orientation.
        // Recalibrating here does not move the robot or the PC video camera.
        if(grip&&!previousGrip&&tracked&&manual&&!requireRelease) headAngles.Calibrate(rotation);
        previousGrip=grip;
        previousRecenter=recenter;previousMode=state==null?"":state.mode;
        Vector2 angles=headAngles.Read(rotation);
        command.yaw=angles.x;
        command.pitch=angles.y;
        command.enabled=calibrated&&manual&&state.headControlAvailable&&grip&&!requireRelease&&tracked;
        command.tracked=tracked;
        if(state!=null&&Time.realtimeSinceStartup>=nextSend) { nextSend=Time.realtimeSinceStartup+.05f;command.sequence++;command.stateSequence=state.sequence;network.SetCommand(JsonUtility.ToJson(command)); }
        ApplyTracking();
        label.color=videoLive?Color.white:Color.yellow;
        string instruction=state!=null&&state.mode!="manual"?"Head control: Manual mode only":
            !tracked?"Head tracking/presence unavailable":!fresh?"Waiting for fresh robot data":
            requireRelease||state.reason=="Release enable before re-enabling"?"Release grip, then hold again":
            !grip?"Hold right side grip":state.headControlActive?"Head following":"Head control waiting";
        string mode=state!=null&&!string.IsNullOrEmpty(state.mode)?state.mode.ToUpperInvariant():"CONNECTING";
        label.text=(videoLive?"LIVE VIDEO":"WAITING FOR VIDEO")+" | "+mode+"\n"+instruction;
        if(Time.realtimeSinceStartup-videoMetricsAt>=5)
        {
            Debug.Log("QUEST_VIDEO_METRICS: mode="+mode+" decoded="+decodedFrames+" fps="+(decodedFrames/Mathf.Max(.001f,Time.realtimeSinceStartup-videoMetricsAt)).ToString("F1")+" lastFrame="+lastVideo+" videoLive="+videoLive);
            decodedFrames=0;videoMetricsAt=Time.realtimeSinceStartup;
        }
        if(Time.realtimeSinceStartup>=nextDiagnostics)
        {
            nextDiagnostics=Time.realtimeSinceStartup+2;
            string diagnostic="pose="+pose+" presenceKnown="+input.PresenceKnown+" present="+input.Present+" grip="+grip+" focused="+focused+" paused="+paused+" video="+videoLive+" mode="+mode+" enabled="+command.enabled;
            if(diagnostic!=previousDiagnostics) { Debug.Log("QUEST_STREAM_INPUT: "+diagnostic);previousDiagnostics=diagnostic; }
        }
    }
    void ApplyTracking()
    {
        if(input!=null && input.Read(out Vector3 p,out Quaternion q)) eye.transform.SetPositionAndRotation(p,q);
    }
    void OnApplicationFocus(bool value) {focused=value;requireRelease=true;if(!value)calibrated=false;network?.ClearCommand();}
    void OnApplicationPause(bool value) {paused=value;requireRelease=true;if(value)calibrated=false;network?.ClearCommand();}
    void OnDestroy() {Application.onBeforeRender-=ApplyTracking;network?.Dispose();input?.Dispose();}
}
