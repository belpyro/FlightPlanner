using System;
using System.Linq;
using UnityEngine;

namespace FlightPlanner
{
    internal sealed class TrajectoryChart
    {
        private const int FillWidth = 256, FillHeight = 96;
        private Result result;
        private Vector2[] samples;
        private Texture2D fill;
        private double xMax, yMax;
        private int peak, insertion;

        internal void Draw(Rect bounds, Result value, bool orbit, WindowStyles styles)
        {
            if (Event.current.type != EventType.Repaint) return;
            if (result != value || samples == null) SetResult(value);
            var axis = orbit ? "Время, мин" : "Дальность, км";
            GUI.Label(new Rect(bounds.x, bounds.y, bounds.width, 18), "Высота, км", styles.Note);
            GUI.Label(new Rect(bounds.x, bounds.yMax - 17, bounds.width, 17), axis, styles.Value);
            var plot = new Rect(bounds.x + 35, bounds.y + 22, Math.Max(1, bounds.width - 40), bounds.height - 62);

            if (fill != null) GUI.DrawTexture(plot, fill);
            for (int i = 0; i <= 3; i++)
            {
                var y = plot.yMax - plot.height * i / 3;
                Paint(new Rect(plot.x, y, plot.width, 1), WindowStyles.Grid);
                if (value != null)
                    GUI.Label(new Rect(bounds.x, y - 8, 30, 16), (yMax * i / 3000).ToString("F0"), styles.Note);
            }
            Paint(new Rect(plot.x, plot.y, 1, plot.height), WindowStyles.Grid);
            if (value == null) return;

            GUI.Label(new Rect(plot.x, plot.yMax + 2, 35, 16), "0", styles.Note);
            GUI.Label(new Rect(plot.xMax - 65, plot.yMax + 2, 65, 16),
                (xMax / (orbit ? 60 : 1000)).ToString("F0"), styles.Value);
            var color = GUI.color;
            GUI.color = WindowStyles.Curve;
            var dashPhase = 0f;
            for (int i = 1; i < samples.Length; i++)
                Line(Point(plot, samples[i - 1]), Point(plot, samples[i]), orbit && i > insertion, ref dashPhase);
            GUI.color = color;

            Marker(plot, peak, "Апогей", styles);
            if (orbit && Math.Abs(samples[peak].x - samples[insertion].x) > .22f)
                Marker(plot, insertion, "Выведение", styles);
            if (!orbit && value.Target.Range <= xMax)
            {
                var x = plot.x + (float)(value.Target.Range / xMax) * plot.width;
                for (var y = plot.yMax - 27; y < plot.yMax; y += 6)
                    Paint(new Rect(x, y, 1, 3), WindowStyles.Curve);
                GUI.Label(new Rect(Math.Max(plot.x, x - 48), plot.yMax - 42, 46, 15), "Цель", styles.Note);
            }
        }

        private void SetResult(Result value)
        {
            Destroy();
            result = value;
            samples = Array.Empty<Vector2>();
            if (value == null) return;
            xMax = Math.Max(1, value.Target.Ballistic ? value.Samples.Max(sample => sample.Range) : value.Samples.Last().Time);
            var highest = Math.Max(1, value.Samples.Max(sample => sample.Altitude));
            var magnitude = Math.Pow(10, Math.Floor(Math.Log10(highest)));
            yMax = Math.Ceiling(highest / magnitude) * magnitude;
            samples = value.Samples.Select(sample => new Vector2(
                Mathf.Clamp01((float)((value.Target.Ballistic ? sample.Range : sample.Time) / xMax)),
                Mathf.Clamp01((float)(sample.Altitude / yMax)))).ToArray();
            peak = Array.IndexOf(samples, samples.OrderByDescending(point => point.y).First());
            insertion = value.Samples.FindLastIndex(sample => sample.Time <= value.Seconds);
            insertion = Math.Max(0, insertion);

            var columns = new float[FillWidth];
            for (int i = 1; i < samples.Length; i++)
            {
                var left = samples[i - 1];
                var right = samples[i];
                if (left.x > right.x) { var swap = left; left = right; right = swap; }
                var first = Mathf.RoundToInt(left.x * (FillWidth - 1));
                var last = Mathf.RoundToInt(right.x * (FillWidth - 1));
                for (int x = first; x <= last; x++)
                {
                    var fraction = first == last ? 1f : (x - first) / (float)(last - first);
                    columns[x] = Mathf.Max(columns[x], Mathf.Lerp(left.y, right.y, fraction));
                }
            }
            var pixels = new Color32[FillWidth * FillHeight];
            var tint = (Color32)WindowStyles.Curve;
            tint.a = 31;
            for (int x = 0; x < FillWidth; x++)
            for (int y = 0; y < Mathf.RoundToInt(columns[x] * FillHeight); y++)
                pixels[y * FillWidth + x] = tint;
            fill = new Texture2D(FillWidth, FillHeight, TextureFormat.RGBA32, false);
            fill.SetPixels32(pixels);
            fill.Apply(false, true);
        }

        private void Marker(Rect plot, int index, string label, WindowStyles styles)
        {
            var point = Point(plot, samples[index]);
            Paint(new Rect(point.x - 2, point.y - 2, 5, 5), WindowStyles.Curve);
            var x = Mathf.Clamp(point.x - 30, plot.x, Math.Max(plot.x, plot.xMax - 68));
            GUI.Label(new Rect(x, point.y - 17, 68, 16), label, styles.Note);
        }

        private static Vector2 Point(Rect plot, Vector2 value) =>
            new Vector2(plot.x + value.x * plot.width, plot.yMax - value.y * plot.height);

        private static void Line(Vector2 start, Vector2 end, bool dashed, ref float dashPhase)
        {
            var vector = end - start;
            if (vector.sqrMagnitude < .001f) return;
            var matrix = GUI.matrix;
            GUIUtility.RotateAroundPivot(Mathf.Atan2(vector.y, vector.x) * Mathf.Rad2Deg, start);
            var length = vector.magnitude;
            if (!dashed) GUI.DrawTexture(new Rect(start.x, start.y, length + 1, 2), Texture2D.whiteTexture);
            else
            {
                for (var offset = -dashPhase; offset < length; offset += 7)
                {
                    var first = Math.Max(0, offset);
                    var last = Math.Min(length, offset + 4);
                    if (last > first) GUI.DrawTexture(new Rect(start.x + first, start.y, last - first, 2), Texture2D.whiteTexture);
                }
                dashPhase = (dashPhase + length) % 7;
            }
            GUI.matrix = matrix;
        }

        internal static void Paint(Rect rect, Color tint)
        {
            if (Event.current.type != EventType.Repaint) return;
            var color = GUI.color;
            GUI.color = tint;
            GUI.DrawTexture(rect, Texture2D.whiteTexture);
            GUI.color = color;
        }

        internal void Destroy()
        {
            if (fill != null) UnityEngine.Object.Destroy(fill);
            fill = null;
        }
    }
}
