using static System.Math;

namespace Robots.Grasshopper;

public class CreateSpeedAccel() : Component(
    "Create Speed",
    "Creates robot speed settings.",
    "Components",
    ComponentIds.CreateSpeed,
    GH_Exposure.tertiary)
{
    protected override void RegisterInputParams(GH_InputParamManager pManager)
    {
        _ = pManager.AddNumberParameter("Translation", "T", "TCP translation speed in mm/s.", GH_ParamAccess.item, 100.0);
        _ = pManager.AddNumberParameter("Rotation", "R", "TCP rotation and swivel speed in rad/s.", GH_ParamAccess.item, PI);
        _ = pManager.AddNumberParameter("External Translation", "Et", "External linear axis speed in mm/s.", GH_ParamAccess.item, 5000.0);
        _ = pManager.AddNumberParameter("External Rotation", "Er", "External rotational axis speed in rad/s.", GH_ParamAccess.item, PI * 6);
        _ = pManager.AddNumberParameter("Accel Translation", "At", "Linear acceleration for UR and Doosan in mm/s².", GH_ParamAccess.item, 2500);
        _ = pManager.AddNumberParameter("Accel Axis", "Aa", "Axis acceleration for UR, Doosan, and Franka Emika in rad/s². Franka assumes max acceleration and jerk of 4π.", GH_ParamAccess.item, 4 * PI);
        _ = pManager.AddNumberParameter("Axis Speed", "As", "Speed of the robot axes in percent of their maximum speeds, above 0 and up to 100. Optional. The simulation applies it to the robot axes, and the Yaskawa post processor writes it as VJ on joint motions. Other manufacturers ignore it in the program code.", GH_ParamAccess.item);
        pManager[6].Optional = true;
        _ = pManager.AddNumberParameter("TCP Speed", "Tc", "TCP translation speed in cm/min, as the Yaskawa pendant shows it (1 cm/min = 1/6 mm/s). Optional. When connected, it replaces Translation.", GH_ParamAccess.item);
        pManager[7].Optional = true;
        _ = pManager.AddNumberParameter("Accel Ratio", "Ar", "Acceleration ratio in percent, from 20 to 100. Optional. Only the Yaskawa post processor uses it, as ACC. The simulation ignores it.", GH_ParamAccess.item);
        pManager[8].Optional = true;
        _ = pManager.AddNumberParameter("Decel Ratio", "Dr", "Deceleration ratio in percent, from 20 to 100. Optional. Only the Yaskawa post processor uses it, as DEC. The simulation ignores it.", GH_ParamAccess.item);
        pManager[9].Optional = true;
    }

    protected override void RegisterOutputParams(GH_OutputParamManager pManager)
    {
        _ = pManager.AddParameter(new SpeedParameter(), "Speed", "S", "Robot speed settings.", GH_ParamAccess.item);
    }

    // The simulation works in mm/s, while the Yaskawa pendant shows cm/min: 1 mm/s = 6 cm/min.
    const double CentimetersPerMinutePerMillimeterPerSecond = 6.0;

    protected override void SolveComponent(IGH_DataAccess DA)
    {
        double translation = DA.Get<double>(0);

        if (DA.MaybeValue<double>(7) is { } tcpSpeed)
        {
            if (!double.IsFinite(tcpSpeed) || tcpSpeed <= 0)
                throw new ArgumentException("TCP Speed must be above 0 cm/min.");

            if (Params.Input[0].SourceCount > 0)
                AddRuntimeMessage(GH_RuntimeMessageLevel.Warning, "Both Translation and TCP Speed are connected. TCP Speed is used.");

            translation = tcpSpeed / CentimetersPerMinutePerMillimeterPerSecond;
        }

        Speed speed = new(
            translation,
            DA.Get<double>(1),
            DA.Get<double>(2),
            DA.Get<double>(3),
            translationAccel: DA.Get<double>(4),
            axisAccel: DA.Get<double>(5),
            axisSpeed: DA.MaybeValue<double>(6),
            accelRatio: DA.MaybeValue<double>(8),
            decelRatio: DA.MaybeValue<double>(9));

        _ = DA.SetData(0, speed);
    }
}
