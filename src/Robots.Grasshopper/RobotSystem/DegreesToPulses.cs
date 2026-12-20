namespace Robots.Grasshopper;

public class DegreesToPulses() : Component(
    "Degrees To Pulses",
    "Converts Yaskawa controller joint degrees to encoder pulses, using the pulsesPerDegree, pulseSign and pulseOffset of each joint in the robot XML.",
    "Utility",
    "{3B7C5A62-0F0D-4A8B-9E54-6D1C2A7F8E19}")
{
    protected override System.Drawing.Bitmap Icon => Util.GetIcon(nameof(DegreesToRadians));

    protected override void RegisterInputParams(GH_InputParamManager pManager)
    {
        _ = pManager.AddNumberParameter("Degrees", "D", "Joint values in Yaskawa controller (pendant) degrees.", GH_ParamAccess.list);
        _ = pManager.AddParameter(new RobotSystemParameter(), "Robot System", "R", "Yaskawa robot system used for the conversion.", GH_ParamAccess.item);
        _ = pManager.AddIntegerParameter("Mechanical Group", "G", "Mechanical group index.", GH_ParamAccess.item, 0);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager pManager)
    {
        _ = pManager.AddIntegerParameter("Pulses", "P", "Joint values in encoder pulses.", GH_ParamAccess.list);
    }

    protected override void SolveComponent(IGH_DataAccess DA)
    {
        var degrees = DA.List<double>(0);
        var robotSystem = DA.Get<RobotSystem>(1);
        var group = DA.Get<int>(2);

        if (robotSystem is not SystemYaskawa yaskawa)
            throw new ArgumentException("Degrees To Pulses requires a Yaskawa robot system.");

        var pulses = new int[degrees.Length];

        for (int i = 0; i < degrees.Length; i++)
            pulses[i] = yaskawa.DegreeToPulse(degrees[i], i, group);

        _ = DA.SetDataList(0, pulses);
    }
}
