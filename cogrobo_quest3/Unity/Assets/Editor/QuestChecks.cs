using System;
using UnityEditor;
using UnityEngine;

public static class QuestChecks
{
    public static void Run()
    {
        try
        {
            Vector2 neutral = QuestRobotEye.RelativeHeadAngles(Quaternion.Euler(15,40,0),Quaternion.Euler(15,40,0));
            Check(neutral.magnitude < 1e-5f, "Recenter must not command movement");
            Vector2 right = QuestRobotEye.RelativeHeadAngles(Quaternion.identity,Quaternion.Euler(0,30,0));
            Check(Mathf.Abs(right.x-Mathf.PI/6)<1e-5f && Mathf.Abs(right.y)<1e-5f,"Right-turn mapping");
            Vector2 down = QuestRobotEye.RelativeHeadAngles(Quaternion.identity,Quaternion.Euler(20,0,0));
            Check(Mathf.Abs(down.y-Mathf.PI/9)<1e-5f,"Downward pitch mapping");
            Quaternion fixedView=Quaternion.Euler(25,70,0);
            Quaternion rig=QuestRobotEye.ViewRotation(Quaternion.Euler(0,40,0),Quaternion.Euler(0,10,0),fixedView);
            Check(Quaternion.Angle(rig,Quaternion.Euler(0,30,0)*fixedView)<.01f,"Base turns anchor once");
            // Feedback head orientation is deliberately absent from the rig calculation.
            var root=new GameObject("Quest-only renderer check");
            var preview=root.AddComponent<GreenhousePreview>(); preview.questMode=true;
            Check(root.GetComponent<RobotDesktopControl>()==null,"No desktop/base/arm control component");
            UnityEngine.Object.DestroyImmediate(root);
            Debug.Log("QUEST_OFFLINE_CHECKS_PASSED: neutral calibration, yaw/pitch, base anchor, no desktop command component");
            EditorApplication.Exit(0);
        }
        catch(Exception error) { Debug.LogException(error); EditorApplication.Exit(1); }
    }
    static void Check(bool value,string message) { if(!value) throw new Exception(message); }
}
