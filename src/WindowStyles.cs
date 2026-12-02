using System.Collections.Generic;
using UnityEngine;

namespace FlightPlanner
{
    internal sealed class WindowStyles
    {
        internal static readonly Color Grid = new Color32(80, 99, 106, 255);
        internal static readonly Color Curve = new Color32(120, 199, 190, 255);
        internal static readonly Color Divider = new Color32(67, 80, 88, 255);
        private static readonly Color Text = new Color32(225, 234, 235, 255);
        private static readonly Color Muted = new Color32(186, 203, 205, 255);
        private readonly List<Texture2D> textures = new List<Texture2D>();
        internal readonly GUIStyle Frame, Header, Tabs, Panel, Title, Heading, Label, Note, Value, Input, Button, Primary, Tab, Selected;
        internal readonly GUIStyle Inset, StageRow, ActiveStageRow;
        internal readonly GUIStyle PadWarning, PadWarningTab, PadWarningSelected;

        internal WindowStyles(GUISkin skin)
        {
            Frame = Surface(new Color32(34, 43, 48, 255), 1, 1, 1, 1);
            Frame.normal.background = Tile(new Color32(34, 43, 48, 255), new Color32(85, 99, 104, 255));
            Frame.onNormal.background = Frame.normal.background;
            Frame.border = new RectOffset(1, 1, 1, 1);
            Header = Surface(new Color32(22, 31, 35, 255), 16, 16, 10, 9);
            Tabs = Surface(new Color32(27, 36, 41, 255), 12, 12, 6, 0);
            Panel = new GUIStyle { padding = new RectOffset(15, 15, 12, 12) };
            Label = TextStyle(skin.label, Text, 13);
            Note = TextStyle(skin.label, Muted, 12);
            Title = TextStyle(skin.label, Text, 17, FontStyle.Bold);
            Heading = TextStyle(skin.label, Text, 14, FontStyle.Bold);
            Value = new GUIStyle(Label) { alignment = TextAnchor.UpperRight };

            var border = new Color32(91, 107, 113, 255);
            Button = Control(skin.button, new Color32(51, 63, 70, 255), new Color32(62, 76, 83, 255), border);
            Primary = Control(skin.button, new Color32(55, 104, 100, 255), new Color32(67, 124, 118, 255), Curve);
            Tab = Control(skin.button, new Color32(40, 50, 56, 255), new Color32(51, 63, 70, 255), border);
            Selected = Control(skin.button, new Color32(34, 43, 48, 255), new Color32(42, 55, 59, 255), border);
            Selected.normal.background = Tile(new Color32(34, 43, 48, 255), border, Curve);
            Selected.hover.background = Selected.active.background = Selected.normal.background;
            Selected.fontStyle = FontStyle.Bold;
            var warning = new Color32(242, 190, 107, 255);
            var warningBorder = new Color32(156, 116, 61, 255);
            PadWarning = TextStyle(skin.label, warning, 12);
            PadWarningTab = Control(skin.button, new Color32(69, 52, 35, 255), new Color32(89, 65, 39, 255), warningBorder);
            PadWarningSelected = Control(skin.button, new Color32(89, 65, 39, 255), new Color32(107, 77, 43, 255), warning);
            PadWarningSelected.fontStyle = FontStyle.Bold;
            Input = Control(skin.textField, new Color32(23, 33, 38, 255), new Color32(26, 39, 44, 255), border);
            Input.alignment = TextAnchor.MiddleLeft;
            Input.focused.background = Tile(new Color32(23, 33, 38, 255), Curve);
            Inset = Surface(new Color32(27, 36, 41, 255), 9, 9, 6, 4);
            var stageHover = new Color32(49, 66, 73, 255);
            StageRow = Control(skin.button, Color.clear, stageHover, Color.clear);
            ActiveStageRow = Control(skin.button, stageHover, stageHover, stageHover);
            StageRow.fixedHeight = ActiveStageRow.fixedHeight = 38;
        }

        private GUIStyle Surface(Color color, int left, int right, int top, int bottom)
        {
            var style = new GUIStyle { padding = new RectOffset(left, right, top, bottom) };
            style.normal.background = Tile(color, color);
            return style;
        }

        private static GUIStyle TextStyle(GUIStyle source, Color color, int size, FontStyle weight = FontStyle.Normal)
        {
            var style = new GUIStyle(source)
            {
                richText = false, wordWrap = true, fontSize = size, fontStyle = weight,
                alignment = TextAnchor.UpperLeft, padding = new RectOffset(0, 0, 1, 1),
                margin = new RectOffset(0, 0, 0, 0),
            };
            style.normal.textColor = color;
            style.normal.background = null;
            return style;
        }

        private GUIStyle Control(GUIStyle source, Color background, Color hover, Color border)
        {
            var style = new GUIStyle(source)
            {
                fontSize = 13, wordWrap = false, alignment = TextAnchor.MiddleCenter, fixedHeight = 29,
                padding = new RectOffset(8, 8, 3, 3), margin = new RectOffset(0, 0, 0, 0),
                border = new RectOffset(3, 3, 3, 3), stretchWidth = true,
            };
            style.normal.background = Tile(background, border);
            style.hover.background = style.active.background = style.focused.background = Tile(hover, border);
            style.normal.textColor = style.hover.textColor = style.active.textColor = style.focused.textColor = Text;
            return style;
        }

        private Texture2D Tile(Color fill, Color edge, Color? top = null)
        {
            const int size = 7;
            var image = new Texture2D(size, size, TextureFormat.RGBA32, false) { filterMode = FilterMode.Point };
            for (int y = 0; y < size; y++)
            for (int x = 0; x < size; x++)
            {
                var border = x == 0 || x == size - 1 || y == 0 || y == size - 1;
                image.SetPixel(x, y, y >= size - 2 && top.HasValue ? top.Value : border ? edge : fill);
            }
            image.Apply(false, true);
            textures.Add(image);
            return image;
        }

        internal void Destroy()
        {
            foreach (var texture in textures) Object.Destroy(texture);
        }
    }
}
