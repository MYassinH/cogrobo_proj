using System;
using UnityEngine;

public static class QuestInputChecks
{
    static void Near(float actual,float expected,string context)
    {
        if(Mathf.Abs(actual-expected)>.001f) throw new Exception(context+": expected "+expected+", got "+actual);
    }
    public static void Run()
    {
        var input=new QuestHeadAngles();
        // The reported failure: wearer faces away from the app's startup heading.
        // A fresh grip must work equally in both directions at any world heading.
        foreach(float heading in new[]{-179f,-120f,0f,120f,179f})
        {
            Quaternion origin=Quaternion.Euler(0,heading,0);
            input.Calibrate(origin);
            Near(input.Read(origin).x,0,"No jump on grip at "+heading);
            Near(input.Read(origin*Quaternion.Euler(0,25,0)).x,25*Mathf.Deg2Rad,"Right turn at "+heading);
            Near(input.Read(origin*Quaternion.Euler(0,-25,0)).x,-25*Mathf.Deg2Rad,"Left turn at "+heading);
            Near(input.Read(origin*Quaternion.Euler(15,0,0)).y,15*Mathf.Deg2Rad,"Tilt at "+heading);
        }
        // Passing through atan2's +/-180-degree seam must not flip the target.
        input.Calibrate(Quaternion.identity);
        foreach(float heading in new[]{60f,120f,170f,190f,220f})
            Near(input.Read(Quaternion.Euler(0,heading,0)).x,Mathf.Min(heading*Mathf.Deg2Rad,1.1f),"Yaw wrap at "+heading);
        // Releasing and gripping again resets a saturated input without a jump.
        Quaternion newGrip=Quaternion.Euler(0,220,0);
        input.Calibrate(newGrip);
        Near(input.Read(newGrip).x,0,"New grip resets saturation");
        Near(input.Read(newGrip*Quaternion.Euler(0,-20,0)).x,-20*Mathf.Deg2Rad,"Reverse after new grip");
        Debug.Log("QUEST_INPUT_CHECKS_PASSED: both directions at arbitrary headings, tilt, yaw wrap, fresh grip without jump");
    }
}
