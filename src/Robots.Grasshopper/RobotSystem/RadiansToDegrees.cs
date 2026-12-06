namespace Robots.Grasshopper;

public class RadiansToDegrees() : Component(
    "Radians To Degrees",
    "Converts joint radians to manufacturer-specific degrees.",
    "Utility",
    "{4E1FEE25-88CB-4D9E-B6F8-9B6ECEA36E2D}")
{
    protected override System.Drawing.Bitmap Icon => Util.GetIcon(nameof(DegreesToRadians));

    protected override void RegisterInputParams(GH_InputParamManager pManager)
    {
        _ = pManager.AddParameter(new JointsParameter(), "Radians", "R", "Joint values in radians, as solved by the kinematics.", GH_ParamAccess.item);
        _ = pManager.AddParameter(new RobotSystemParameter(), "Robot System", "S", "Robot system used for the conversion.", GH_ParamAccess.item);
        _ = pManager.AddIntegerParameter("Mechanical Group", "G", "Mechanical group index.", GH_ParamAccess.item, 0);
    }

    protected override void RegisterOutputParams(GH_OutputParamManager pManager)
    {
        _ = pManager.AddNumberParameter("Degrees", "D", "Joint values in manufacturer-specific degrees.", GH_ParamAccess.list);
    }

    protected override void SolveComponent(IGH_DataAccess DA)
    {
        var radians = DA.Get<double[]>(0);
        var robotSystem = DA.Get<RobotSystem>(1);
        var group = DA.Get<int>(2);
        var degrees = new double[radians.Length];

        for (int i = 0; i < radians.Length; i++)
            degrees[i] = robotSystem.RadianToDegree(radians[i], i, group);

        _ = DA.SetDataList(0, degrees);
    }
}
