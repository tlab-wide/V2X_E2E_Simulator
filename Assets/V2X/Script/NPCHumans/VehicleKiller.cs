using System;
using System.Collections;
using System.Collections.Generic;
using AWSIM;
using UnityEngine;

public class VehicleKiller : MonoBehaviour
{
    
    private void OnTriggerEnter(Collider other)
    {
        WaypointFollower waypointFollower = other.GetComponent<WaypointFollower>();
        if (waypointFollower == null)
        {
            waypointFollower = other.GetComponentInParent<WaypointFollower>();
        }

        if (waypointFollower != null)
        {
            waypointFollower.Despawn();     // back to its spawner's pool, or destroyed if it is not pooled
        }
    }
}
