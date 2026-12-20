namespace Robots.Grasshopper;

public class PulsesToDegrees() : Component(
    "Pulses To Degrees",
    "Converts Yaskawa encoder pulses to controller joint degrees, using the pulsesPerDegree, pulseSign and pulseOffset of each joint in the robot XML. Inverse of Degrees To Pulses.",
    "Utility",
    "{6041FC52-DBB6-4A3E-82C7-BB5E85828097}")
{
    protected override System.Drawing.Bitmap Icon => Util.GetIcon(nameof(DegreesToRadians));

    protected override void RegisterInputParams(GH_InputParamManager pManager)
    {
        _ = pManager.AddNumberParameter("Pulses", "P", "Joint values in encoder pulses.", GH_ParamAccess.list);
        _ = pManager.AddParameter(new RobotSystemParameter(), "Robot System", "R", "Yaskawa robot system used for the conversion.", GH_ParamAccess.item);
        _ = pManager.AddIntegerParameter("Mechanical Group", "G", "Mechanical group index.", GH_ParamAccess.item, 0);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager pManager)
    {
        _ = pManager.AddNumberParameter("Degrees", "D", "Joint values in Yaskawa controller (pendant) degrees.", GH_ParamAccess.list);
    }

    protected override void SolveComponent(IGH_DataAccess DA)
    {
        var pulses = DA.List<double>(0);
        var robotSystem = DA.Get<RobotSystem>(1);
        var group = DA.Get<int>(2);

        if (robotSystem is not SystemYaskawa yaskawa)
            throw new ArgumentException("Pulses To Degrees requires a Yaskawa robot system.");

        var degrees = new double[pulses.Length];

        for (int i = 0; i < pulses.Length; i++)
            degrees[i] = yaskawa.PulseToDegree(pulses[i], i, group);

        _ = DA.SetDataList(0, degrees);
    }
}
