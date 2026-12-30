using System;
using System.Drawing;
using System.Linq;
using System.Reflection;
using System.Windows.Forms;
using CartPolePhysics.DoublePole;
using Xunit;
using ZedGraph;

namespace CartPoleWinForms.Tests;

public class GraphScaleTests
{
    [Fact]
    public void InitialScalesShowEverySampleInItsOwnUnits()
    {
        using var form = new Form1();
        var graph = Assert.Single(form.Controls.OfType<ZedGraphControl>());
        var panes = graph.MasterPane.PaneList;

        Assert.True(graph.IsSynchronizeXAxes);
        Assert.False(graph.IsSynchronizeYAxes);
        Assert.Collection(panes,
            pane => CheckPane(pane, "rad", "Pole 1 angle", "Pole 2 angle"),
            pane => CheckPane(pane, "m", "Cart position"),
            pane => CheckPane(pane, "m/s", "Cart velocity"));
        Assert.True(panes.Last().XAxis.Scale.IsVisible);
        Assert.Equal("Time (s)", panes.Last().XAxis.Title.Text);
    }

    [Fact]
    public void CurvesUseTheStateVariablesNamedInTheLegend()
    {
        using var form = new Form1();
        var graph = Assert.Single(form.Controls.OfType<ZedGraphControl>());
        var curves = graph.MasterPane.PaneList.SelectMany(pane => pane.CurveList)
            .ToDictionary(curve => curve.Label.Text);
        double[] state = [0, 0, Math.PI / 2, 0, Math.PI, 0];
        var physics = new CartDoublePolePhysicsRK2<double>(0.01, state);
        for(int i=0; i <= 1500; i++)
        {
            if(i > 0)
                physics.Update(0.0);

            Assert.Equal(state[0], curves["Cart position"][i].Y);
            Assert.Equal(state[1], curves["Cart velocity"][i].Y);
            Assert.Equal(state[2], curves["Pole 1 angle"][i].Y);
            Assert.Equal(state[4], curves["Pole 2 angle"][i].Y);
        }
    }

    private static void CheckPane(GraphPane pane, string unit, params string[] labels)
    {
        Assert.True(pane.YAxis.IsVisible);
        Assert.True(pane.YAxis.Title.IsVisible);
        Assert.Equal(unit, pane.YAxis.Title.Text);
        Assert.True(pane.Legend.IsVisible);
        Assert.Equal(labels, pane.CurveList.Select(curve => curve.Label.Text));
        foreach(CurveItem curve in pane.CurveList)
        {
            Assert.True(curve.IsVisible);
            Assert.Same(pane.YAxis, curve.GetYAxis(pane));
            Assert.Equal(1501, curve.NPts);
            for(int i=0; i < curve.NPts; i++)
            {
                Assert.Equal(i / 100.0, curve[i].X, 1e-12);
                Assert.InRange(curve[i].X, pane.XAxis.Scale.Min, pane.XAxis.Scale.Max);
                Assert.InRange(curve[i].Y, pane.YAxis.Scale.Min, pane.YAxis.Scale.Max);
            }
        }
    }

    [Theory]
    [InlineData(480, 350)]
    [InlineData(640, 400)]
    [InlineData(1280, 720)]
    public void TimeAxesLineUpAfterResize(int width, int height)
    {
        using var form = new Form1 { ClientSize = new Size(width, height) };
        var graph = Assert.Single(form.Controls.OfType<ZedGraphControl>());
        // Rendering offscreen lets ZedGraph measure the labels and lay out the plots.
        using var image = graph.MasterPane.GetImage();
        CheckTimeAxes(graph, 0, 15);
    }

    [Fact]
    public void TimeAxesLineUpAfterRectangleZoomAndUndo()
    {
        using var form = new Form1 { ClientSize = new Size(800, 450) };
        var graph = Assert.Single(form.Controls.OfType<ZedGraphControl>());
        using var image = new Bitmap(graph.Width, graph.Height);
        graph.DrawToBitmap(image, graph.ClientRectangle);

        // A shallow drag in the position plot makes its tick labels wider.
        GraphPane position = graph.MasterPane.PaneList[1];
        RectangleF chart = position.Chart.Rect;
        int x = (int)(chart.Left + 0.4f * chart.Width);
        int y = (int)(chart.Top + 0.4f * chart.Height);
        SendMouse("OnMouseDown", x, y);
        SendMouse("OnMouseUp", x + 100, y + 9);

        graph.DrawToBitmap(image, graph.ClientRectangle);
        var scale = position.XAxis.Scale;
        Assert.True(scale.Min > 0 && scale.Max < 15);
        CheckTimeAxes(graph, scale.Min, scale.Max);

        graph.ZoomOut(position);
        graph.DrawToBitmap(image, graph.ClientRectangle);
        CheckTimeAxes(graph, 0, 15);
        Assert.Equal(chart.Left, position.Chart.Rect.Left, 1f);
        Assert.Equal(chart.Right, position.Chart.Rect.Right, 1f);

        // Raise WinForms mouse events on the offscreen control without moving the cursor.
        void SendMouse(string method, int x, int y)
        {
            var args = new MouseEventArgs(MouseButtons.Left, 1, x, y, 0);
            typeof(Control).GetMethod(method, BindingFlags.Instance | BindingFlags.NonPublic)!
                .Invoke(graph, [args]);
        }
    }

    private static void CheckTimeAxes(ZedGraphControl graph, double min, double max)
    {
        RectangleF first = graph.GraphPane.Chart.Rect;
        foreach(GraphPane pane in graph.MasterPane.PaneList)
        {
            Assert.True(pane.Chart.Rect.Width > 0 && pane.Chart.Rect.Height > 0);
            Assert.Equal(min, pane.XAxis.Scale.Min);
            Assert.Equal(max, pane.XAxis.Scale.Max);
            Assert.Equal(first.Left, pane.Chart.Rect.Left, 1f);
            Assert.Equal(first.Right, pane.Chart.Rect.Right, 1f);
        }
    }
}
