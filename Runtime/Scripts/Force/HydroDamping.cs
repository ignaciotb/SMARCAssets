using System.Linq;
using UnityEngine;

namespace Force
{
    /// <summary>
    /// Per-axis linear + quadratic hydrodynamic damping (Fossen-style diagonal model):
    ///
    ///     F_i   = -(D_lin_i + D_quad_i * |v_i|) * v_i      for surge, sway, heave
    ///     tau_i = -(D_lin_i + D_quad_i * |w_i|) * w_i      for roll, pitch, yaw
    ///
    /// with v the body-frame velocity of the centre of mass and w the body-frame angular velocity.
    /// Unlike the body's built-in linearDamping/angularDamping (one isotropic, linear number each),
    /// this lets every axis have its own damping and lets drag grow with speed, so fast motions
    /// (e.g. a full-stick spin) saturate the way a real vehicle does.
    ///
    /// The coefficients are given per vehicle axis (x = surge/roll, y = sway/pitch, z = heave/yaw),
    /// not in Unity axes. Signs do not matter for a diagonal damping model.
    ///
    /// When using this, set the ForcePoints' UnderwaterDrag/UnderwaterAngularDrag to 0 so the
    /// damping is not counted twice.
    /// </summary>
    [AddComponentMenu("Smarc/Force/Hydro Damping")]
    public class HydroDamping : MonoBehaviour
    {
        [Header("Connected Body")]
        public ArticulationBody ConnectedArticulationBody;
        public Rigidbody ConnectedRigidbody;

        [Header("Translational damping (x=surge, y=sway, z=heave)")]
        [Tooltip("Linear damping [N s/m]")]
        public Vector3 LinearDamping = Vector3.zero;
        [Tooltip("Quadratic damping [N s^2/m^2]")]
        public Vector3 QuadraticDamping = Vector3.zero;

        [Header("Rotational damping (x=roll, y=pitch, z=yaw)")]
        [Tooltip("Linear damping [N m s/rad]")]
        public Vector3 AngularLinearDamping = Vector3.zero;
        [Tooltip("Quadratic damping [N m s^2/rad^2]")]
        public Vector3 AngularQuadraticDamping = Vector3.zero;

        [Header("Water")]
        [Tooltip("Scale the damping by the fraction of this body's ForcePoints that are underwater. " +
                 "If the body has no ForcePoints, the damping is always applied.")]
        public bool ScaleWithSubmersion = true;

        [Header("Debug (read only)")]
        public Vector3 AppliedForceBody;   // vehicle axes: surge, sway(right), heave(up)
        public Vector3 AppliedTorqueBody;  // vehicle axes: roll, pitch, yaw (Unity sign convention)

        MixedBody body;
        ForcePoint[] forcePoints;

        void Awake()
        {
            body = new MixedBody(ConnectedArticulationBody, ConnectedRigidbody);
            if (!body.isValid)
            {
                Debug.LogWarning($"{gameObject.name}: HydroDamping needs ConnectedArticulationBody or ConnectedRigidbody.");
                enabled = false;
                return;
            }
            forcePoints = body.gameObject.GetComponentsInChildren<ForcePoint>()
                .Where(p => (ConnectedArticulationBody != null && p.ConnectedArticulationBody == ConnectedArticulationBody) ||
                            (ConnectedRigidbody != null && p.ConnectedRigidbody == ConnectedRigidbody))
                .ToArray();
        }

        void FixedUpdate()
        {
            if (Physics.simulationMode == SimulationMode.FixedUpdate) DoUpdate();
        }

        static float Damp(float lin, float quad, float x) => -(lin + quad * Mathf.Abs(x)) * x;

        public void DoUpdate()
        {
            if (body == null || !body.isValid) return;

            float submerged = 1f;
            if (ScaleWithSubmersion && forcePoints != null && forcePoints.Length > 0)
                submerged = forcePoints.Count(p => p.IsUnderwater) / (float)forcePoints.Length;
            if (submerged <= 0f) return;

            var tf = body.transform;
            // Unity body axes: x = right, y = up, z = forward
            Vector3 v = tf.InverseTransformDirection(body.velocity);         // centre-of-mass velocity
            Vector3 w = tf.InverseTransformDirection(body.angularVelocity);

            var fLocal = new Vector3(
                Damp(LinearDamping.y, QuadraticDamping.y, v.x),   // sway
                Damp(LinearDamping.z, QuadraticDamping.z, v.y),   // heave
                Damp(LinearDamping.x, QuadraticDamping.x, v.z));  // surge
            var tLocal = new Vector3(
                Damp(AngularLinearDamping.y, AngularQuadraticDamping.y, w.x),   // pitch
                Damp(AngularLinearDamping.z, AngularQuadraticDamping.z, w.y),   // yaw
                Damp(AngularLinearDamping.x, AngularQuadraticDamping.x, w.z));  // roll
            fLocal *= submerged;
            tLocal *= submerged;

            AppliedForceBody = new Vector3(fLocal.z, fLocal.x, fLocal.y);
            AppliedTorqueBody = new Vector3(tLocal.z, tLocal.x, tLocal.y);

            Vector3 com = tf.TransformPoint(body.centerOfMass);
            body.AddForceAtPosition(tf.TransformDirection(fLocal), com, ForceMode.Force);
            body.AddTorque(tf.TransformDirection(tLocal), ForceMode.Force);
        }
    }
}
