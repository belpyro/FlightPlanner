using System;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;
using UnityEngine.EventSystems;

namespace FlightPlanner
{
    public sealed partial class EditorWindow
    {
        private const string PayloadPickLock = "FlightPlannerPayloadPick";
        private enum PayloadPick { None, Root, Exclude }
        private PayloadPick payloadPick;
        private int payloadPickFrame;
        private bool payloadDirty, payloadUseSeparators = true;
        private Part payloadRoot;
        private Part[] payloadParts = Array.Empty<Part>();
        private Part[] highlightedPayload = Array.Empty<Part>();
        private readonly HashSet<Part> excludedPayloadParts = new HashSet<Part>();
        private double payloadMass;
        private Vector3 payloadSize;
        private string payloadMessage;

        private void BeginPayloadPick(PayloadPick mode)
        {
            if (!(EditorLogic.fetch?.ship?.parts.Count > 0))
            {
                payloadMessage = "Загрузи сборку в VAB, чтобы выбрать полезную нагрузку.";
                return;
            }
            payloadPick = mode;
            payloadPickFrame = Time.frameCount;
            payloadMessage = null;
            InputLockManager.SetControlLock(ControlTypes.EDITOR_PAD_PICK_PLACE | ControlTypes.EDITOR_PAD_PICK_COPY, PayloadPickLock);
        }

        private void StopPayloadPick()
        {
            if (payloadPick == PayloadPick.None) return;
            payloadPick = PayloadPick.None;
            InputLockManager.RemoveControlLock(PayloadPickLock);
        }

        private void UpdatePayloadSelection()
        {
            if (payloadDirty)
            {
                payloadDirty = false;
                RefreshPayloadSelection();
            }
            if (payloadPick == PayloadPick.None || Time.frameCount == payloadPickFrame) return;
            if (Input.GetKeyDown(KeyCode.Escape))
            {
                StopPayloadPick();
                return;
            }
            if (!Input.GetMouseButtonUp(0)) return;
            var mouse = Input.mousePosition;
            if (window.Contains(new Vector2(mouse.x, Screen.height - mouse.y)) ||
                (EventSystem.current != null && EventSystem.current.IsPointerOverGameObject())) return;

            var part = Mouse.HoveredPart;
            var ship = EditorLogic.fetch?.ship;
            if (part == null || ship == null || !ship.parts.Contains(part)) return;
            if (payloadPick == PayloadPick.Root)
            {
                payloadRoot = part;
                excludedPayloadParts.Clear();
            }
            else
            {
                if (part == payloadRoot || !payloadParts.Contains(part))
                {
                    payloadMessage = "Щёлкни первую деталь ветки, которую нужно убрать из подсвеченной нагрузки.";
                    return;
                }
                excludedPayloadParts.Add(part);
            }
            StopPayloadPick();
            RefreshPayloadSelection();
            if (payloadParts.Length > 0) sizingRequested = true;
        }

        private void RefreshPayloadSelection()
        {
            if (ReferenceEquals(payloadRoot, null)) return;
            var ship = EditorLogic.fetch?.ship;
            if (payloadRoot == null || ship == null || !ship.parts.Contains(payloadRoot))
            {
                ClearPayloadSelection();
                payloadMessage = "Выбранная деталь больше не в сборке. Выбери нагрузку снова.";
                return;
            }

            try
            {
                excludedPayloadParts.RemoveWhere(part => part == null || !ship.parts.Contains(part));
                var selected = PayloadSelection.ConnectedTo(payloadRoot, ship.parts.Where(part => part != null).ToArray(),
                    part => part.parent, (first, second) => payloadUseSeparators && PayloadSelection.Separates(first, second),
                    excludedPayloadParts);
                // Use the native editor mass calculation on a separate, temporary parts list.
                var payload = new ShipConstruct();
                payload.parts.AddRange(selected);
                payload.GetShipMass(out var dry, out var resources);
                var size = ShipConstruction.CalculateCraftSize(payload.parts, ship.parts[0]);
                var mass = (dry + (double)resources) * 1000;
                if (!(mass > 0 && size.y > 0 && Math.Max(size.x, size.z) > 0))
                    throw new InvalidOperationException("Для выбранных деталей нет положительной массы или габаритов.");
                var changed = payloadParts.Length == 0 || payloadMass != mass || payloadSize != size;
                UnhighlightPayload();
                payloadParts = selected;
                payloadMass = mass;
                payloadSize = size;
                payloadMessage = null;
                if (open && !hidden && view == View.Stages) HighlightPayload();
                if (changed) sizingDirty = true;
            }
            catch (Exception ex)
            {
                ClearPayloadSelection();
                payloadMessage = "Не удалось измерить выбранную нагрузку.";
                Debug.LogWarning($"[FlightPlanner] {payloadMessage} {ex.Message}");
            }
        }

        private void ClearPayloadSelection()
        {
            StopPayloadPick();
            UnhighlightPayload();
            payloadRoot = null;
            payloadParts = Array.Empty<Part>();
            excludedPayloadParts.Clear();
            payloadMessage = null;
            sizingDirty = true;
        }

        private void HighlightPayload()
        {
            if (highlightedPayload == payloadParts) return;
            foreach (var part in payloadParts)
            {
                if (part == null) continue;
                part.SetHighlightColor(WindowStyles.Curve);
                part.SetHighlightType(Part.HighlightType.AlwaysOn);
                part.SetHighlight(true, false);
            }
            highlightedPayload = payloadParts;
        }

        private void UnhighlightPayload()
        {
            foreach (var part in highlightedPayload)
            {
                if (part == null) continue;
                part.SetHighlightDefault();
            }
            highlightedPayload = Array.Empty<Part>();
        }

        private void DrawPayloadSelection()
        {
            GUILayout.BeginHorizontal();
            if (GUILayout.Button(payloadPick != PayloadPick.None ? "Отменить выбор" : "Выбрать в VAB", styles.Button))
            {
                if (payloadPick == PayloadPick.None) BeginPayloadPick(PayloadPick.Root);
                else StopPayloadPick();
            }
            if (payloadParts.Length > 0 && GUILayout.Button("Вручную", styles.Button, GUILayout.ExpandWidth(false)))
            {
                ClearPayloadSelection();
                sizingRequested = true;
            }
            GUILayout.EndHorizontal();

            if (payloadPick != PayloadPick.None)
                GUILayout.Label(payloadPick == PayloadPick.Root ? "Щёлкни деталь полезной нагрузки на модели. Esc отменяет выбор." :
                    "Щёлкни первую деталь ветки, которую нужно исключить.", styles.Note);
            if (!string.IsNullOrEmpty(payloadMessage)) GUILayout.Label(payloadMessage, styles.Note);
            if (payloadParts.Length == 0) return;

            GUILayout.Label($"{payloadRoot?.partInfo?.title} · деталей {payloadParts.Length}", styles.Label);
            GUILayout.Label($"{payloadMass:N2} кг с ресурсами · {payloadSize.x:N2} × {payloadSize.y:N2} × {payloadSize.z:N2} м", styles.Label);
            var useSeparators = GUILayout.Toggle(payloadUseSeparators, "Границы по разделителям");
            if (useSeparators != payloadUseSeparators)
            {
                payloadUseSeparators = useSeparators;
                payloadDirty = true;
                sizingRequested = true;
            }
            if (payloadPick == PayloadPick.None && GUILayout.Button("Исключить ветку", styles.Button, GUILayout.ExpandWidth(false)))
                BeginPayloadPick(PayloadPick.Exclude);
        }
    }
}
