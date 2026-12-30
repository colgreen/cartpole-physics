using System;
using System.Drawing;
using System.Windows.Forms;
using ZedGraph;

namespace CartPoleWinForms;

public partial class Form1 : Form
{
    public Form1()
    {
        InitializeComponent();

        // Keep all three plots tall enough for their axis labels.
        MinimumSize = SizeFromClientSize(LogicalToDeviceUnits(new Size(480, 350)));
        Init();
    }

    private void Init()
    {
        MasterPane master = zed.MasterPane;
        master.PaneList.Clear();
        master.InnerPaneGap = 0;
        zed.IsSynchronizeXAxes = true;

        GraphPane angles = AddPane("rad");
        GraphPane position = AddPane("m");
        GraphPane velocity = AddPane("m/s", showTime: true);

        LineItem theta1 = AddLine(angles, "Pole 1 angle", Color.FromArgb(19, 83, 149));
        LineItem theta2 = AddLine(angles, "Pole 2 angle", Color.FromArgb(182, 72, 0));
        LineItem x = AddLine(position, "Cart position", Color.Teal);
        LineItem xv = AddLine(velocity, "Cart velocity", Color.FromArgb(102, 64, 161));
        foreach(GraphSample sample in GraphSimulation.Run())
        {
            theta1.AddPoint(sample.Time, sample.Theta1);
            theta2.AddPoint(sample.Time, sample.Theta2);
            x.AddPoint(sample.Time, sample.X);
            xv.AddPoint(sample.Time, sample.Xv);
        }

        // Leave room for the shared time labels below the last plot.
        using Graphics graphics = zed.CreateGraphics();
        master.SetLayout(graphics, true, [1, 1, 1], [1f, 1f, 1.3f]);
        zed.AxisChange();

        foreach(GraphPane pane in master.PaneList)
        {
            // Start with a tick at every second, then let ZedGraph pick finer ticks on zoom.
            pane.XAxis.Scale.MajorStepAuto = true;

            // Rectangle zoom raises ZoomEvent before ZedGraph updates the tick labels.
            pane.AxisChangeEvent += _ => AlignTimeAxes();
        }

        AlignTimeAxes();
        // Undo can raise ZoomEvent without an axis change event.
        zed.ZoomEvent += (_, _, _) => AlignTimeAxes();
        zed.Resize += (_, _) => AlignTimeAxes();
    }

    private GraphPane AddPane(string unit, bool showTime = false)
    {
        GraphPane pane = new();
        pane.Title.IsVisible = false;
        pane.Border.IsVisible = false;
        pane.Chart.Border.IsVisible = false;
        pane.IsFontsScaled = false;
        pane.Margin.Top = pane.Margin.Bottom = 3;
        pane.Margin.Right = 6;
        pane.Legend.Border.IsVisible = false;
        pane.Legend.Position = LegendPos.TopFlushLeft;
        pane.Legend.FontSpec.Family = "Segoe UI";
        pane.Legend.FontSpec.Size = 13;
        pane.Legend.FontSpec.IsBold = true;

        pane.YAxis.Title.Text = unit;
        pane.XAxis.Title.Text = "Time (s)";
        pane.XAxis.Title.IsVisible = showTime;
        pane.XAxis.Scale.IsVisible = showTime;
        pane.XAxis.Scale.Min = 0;
        pane.XAxis.Scale.Max = GraphSimulation.DurationSecs;
        pane.XAxis.Scale.MajorStep = 1;

        ConfigureAxis(pane.XAxis);
        ConfigureAxis(pane.YAxis);
        zed.MasterPane.Add(pane);
        return pane;
    }

    private void AlignTimeAxes()
    {
        // Tick labels can grow when zooming. Reserve the widest labels on both sides
        // so the same time is drawn at the same horizontal position in every pane.
        using Graphics graphics = zed.CreateGraphics();
        float left = 0, right = 0;
        foreach(GraphPane pane in zed.MasterPane.PaneList)
        {
            pane.YAxis.MinSpace = pane.Y2Axis.MinSpace = 0;
            RectangleF chart = pane.CalcChartRect(graphics);
            left = Math.Max(left, chart.Left - pane.Rect.Left - pane.Margin.Left);
            right = Math.Max(right, pane.Rect.Right - chart.Right - pane.Margin.Right);
        }

        foreach(GraphPane pane in zed.MasterPane.PaneList)
        {
            pane.YAxis.MinSpace = left;
            pane.Y2Axis.MinSpace = right;
        }
    }

    private static void ConfigureAxis(Axis axis)
    {
        axis.Color = Color.SlateGray;
        axis.MinorTic.IsAllTics = false;
        axis.MajorTic.IsInside = axis.MajorTic.IsOpposite = false;
        axis.MajorGrid.IsVisible = true;
        axis.MajorGrid.Color = Color.FromArgb(217, 225, 234);
        axis.MajorGrid.DashOff = 0;
    }

    private static LineItem AddLine(GraphPane pane, string label, Color color)
    {
        LineItem curve = pane.AddCurve(label, new PointPairList(), color, SymbolType.None);
        curve.Line.Width = 2;
        curve.Line.IsAntiAlias = true;

        // Draw a continuous path of straight segments without rounding the measured peaks.
        curve.Line.IsSmooth = true;
        curve.Line.SmoothTension = 0;
        return curve;
    }
}
