using UnityEngine;
using Unity.MLAgents;
using Unity.MLAgents.Sensors;
using Unity.MLAgents.Actuators;
using Random = UnityEngine.Random;

public class DoggyAgent : Agent
{
    [Header("Сервоприводы")]
    public ArticulationBody[] legs;

    [Header("Скорость работы сервоприводов")]
    public float servoSpeed;

    [Header("Тело")]
    public ArticulationBody body;
    private Vector3 defPos;
    private Quaternion defRot;

    [Header("Куб (цель)")]
    public GameObject cube;

    [Header("Сенсоры")]
    public Unity.MLAgentsExamples.GroundContact[] groundContacts;

    [Header("Настройки наград")]
    public float rewardForProgress = 3.0f;
    public float rewardForVelocity = 0.5f;
    public float rewardForFacing = 0.15f;
    public float rewardForStability = 0.1f;
    public float penaltyPerStep = 0.0005f;
    public float penaltyForIdle = 0.01f;
    public float penaltyForSpin = 0.005f;
    public float rewardForGoal = 15.0f;
    public float penaltyForFall = -3.0f;
    public float goalRadius = 1.4f;
    public float minHeight = -0.15f;

    [Header("Curriculum (постепенное усложнение)")]
    public float minSpawnDistance = 2f;
    public float maxSpawnDistance = 8f;

    private float prevDistance = 0f;
    private int currentStep = 0;
    private int maxSteps = 8000;

    public override void Initialize()
    {
        defRot = body.transform.rotation;
        defPos = body.transform.position;
        Time.fixedDeltaTime = 0.02f;
    }

    public void ResetDog()
    {
        Quaternion newRot = Quaternion.Euler(-90, 0, Random.Range(0f, 360f));

        body.TeleportRoot(defPos, newRot);
        body.velocity = Vector3.zero;
        body.angularVelocity = Vector3.zero;

        for (int i = 0; i < 12; i++)
        {
            float randomOffset = Random.Range(
                legs[i].xDrive.lowerLimit * 0.2f,
                legs[i].xDrive.upperLimit * 0.2f
            );
            MoveLeg(legs[i], randomOffset);
            legs[i].velocity = Vector3.zero;
            legs[i].angularVelocity = Vector3.zero;
        }
    }

    public override void OnEpisodeBegin()
    {
        ResetDog();
        currentStep = 0;

        float progress = Mathf.Clamp01((float)Academy.Instance.TotalStepCount / 1000000f);
        float spawnDist = Mathf.Lerp(minSpawnDistance, maxSpawnDistance, progress);

        float actualDist = Random.Range(minSpawnDistance, spawnDist);
        float angle = Random.Range(0f, 360f) * Mathf.Deg2Rad;

        Vector3 offset = new Vector3(
            Mathf.Cos(angle) * actualDist,
            0,
            Mathf.Sin(angle) * actualDist
        );

        cube.transform.position = new Vector3(
            defPos.x + offset.x,
            0.21f,
            defPos.z + offset.z
        );

        prevDistance = Vector3.Distance(body.transform.position, cube.transform.position);
    }

    public override void CollectObservations(VectorSensor sensor)
    {
        Vector3 localPos = body.transform.position - defPos;
        sensor.AddObservation(localPos);

        sensor.AddObservation(body.velocity);
        sensor.AddObservation(body.angularVelocity);

        sensor.AddObservation(body.transform.up);
        sensor.AddObservation(body.transform.right);
        sensor.AddObservation(body.transform.forward);

        Vector3 relativePosition = cube.transform.position - body.transform.position;
        sensor.AddObservation(relativePosition.normalized);
        sensor.AddObservation(relativePosition.magnitude / 15f);

        Vector3 toCube = (cube.transform.position - body.transform.position).normalized;
        float angleToCube = Vector3.SignedAngle(body.transform.right, toCube, Vector3.up) / 180f;
        sensor.AddObservation(angleToCube);

        foreach (var leg in legs)
        {
            float normalizedTarget = Mathf.InverseLerp(
                leg.xDrive.lowerLimit,
                leg.xDrive.upperLimit,
                leg.xDrive.target
            ) * 2f - 1f;
            sensor.AddObservation(normalizedTarget);
            sensor.AddObservation(leg.velocity.magnitude / 10f);
        }

        foreach(var groundContact in groundContacts)
        {
            sensor.AddObservation(groundContact.touchingGround);
        }
    }

    public override void OnActionReceived(ActionBuffers vectorAction)
    {
        currentStep++;

        var actions = vectorAction.ContinuousActions;
        for (int i = 0; i < 12; i++)
        {
            float actionVal = Mathf.Clamp(actions[i], -1f, 1f);
            float angle = Mathf.Lerp(
                legs[i].xDrive.lowerLimit,
                legs[i].xDrive.upperLimit,
                (actionVal + 1f) * 0.5f
            );
            MoveLeg(legs[i], angle);
        }

        if (currentStep >= maxSteps)
        {
            AddReward(-0.5f);
            EndEpisode();
            return;
        }

        float dist = Vector3.Distance(body.transform.position, cube.transform.position);

        if (body.transform.position.y < minHeight)
        {
            AddReward(penaltyForFall);
            EndEpisode();
            return;
        }

        if (dist < goalRadius)
        {
            AddReward(rewardForGoal);
            EndEpisode();
            return;
        }

        float deltaDistance = prevDistance - dist;
        AddReward(deltaDistance * rewardForProgress);
        prevDistance = dist;

        Vector3 targetDir = (cube.transform.position - body.transform.position).normalized;
        float velTowardsGoal = Vector3.Dot(body.velocity, targetDir);
        AddReward(velTowardsGoal * rewardForVelocity * Time.fixedDeltaTime);

        float facing = Vector3.Dot(body.transform.right, targetDir);
        AddReward(facing * rewardForFacing * Time.fixedDeltaTime);

        float uprightness = Vector3.Dot(body.transform.up, Vector3.up);
        AddReward((uprightness - 0.5f) * rewardForStability * Time.fixedDeltaTime);


        float spinPenalty = Mathf.Abs(body.angularVelocity.y) * penaltyForSpin * Time.fixedDeltaTime;
        AddReward(-spinPenalty);

        if (body.velocity.magnitude < 0.15f)
        {
            AddReward(-penaltyForIdle);
        }

        AddReward(-penaltyPerStep);
    }

    void FixedUpdate()
    {
        Debug.DrawRay(body.transform.position, body.transform.right * 2f, Color.blue);
        Debug.DrawLine(body.transform.position, cube.transform.position, Color.yellow);
    }

    void MoveLeg(ArticulationBody leg, float targetAngle)
    {
        leg.GetComponent<Leg>().MoveLeg(targetAngle, servoSpeed);
    }
}

