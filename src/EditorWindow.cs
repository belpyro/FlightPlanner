using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Reflection;
using System.Threading;
using System.Threading.Tasks;
using KSP.UI.Screens;
using MechJebLib.FuelFlowSimulation;
using UnityEngine;

[assembly: KSPAssembly("FlightPlanner", 1, 9, 0)]
[assembly: KSPAssemblyDependency("MechJeb2", 2, 16)]
[assembly: AssemblyVersion("1.9.0.0")]

namespace FlightPlanner
{
    [KSPAddon(KSPAddon.Startup.EditorVAB, false)]
    public sealed partial class EditorWindow : MonoBehaviour
    {
        private const string LockName = "FlightPlannerEditor";
        private static readonly CultureInfo Invariant = CultureInfo.InvariantCulture;
        private static readonly string[] Modes = { "Баллистика", "Вывод на орбиту", "Резонанс", "Подбор ступеней" };
        private ApplicationLauncherButton launcher;
        private Texture2D icon;
        private WindowStyles styles;
        private GUISkin styledSkin;
        private readonly TrajectoryChart chart = new TrajectoryChart();
        private Rect window = new Rect(70, 85, 750, 500);
        private Vector2 scroll;
        private enum View { Ballistic, Orbit, Resonance, Stages }
        private bool open, hidden, locked, advanced, stageDetails, dirty, captureRequested;
        private bool rotationResonance;
        private View view;
        private string range = "7500", minimum = "140", peri = "400", apo = "1600", inc = "90", lan = "",
            ballisticAzimuth = "90", dragArea = "0", qAlpha = "2000", lastStage = "",
            fixedStages = "", unguided = "", coast = "", maxCoast = "450";
        private string status, solvedCraft, solvedLaunchSite;
        private string referenceAltitude = "400", phaseNumerator = "4", phaseDenominator = "3",
            rotationNumerator = "1", rotationDenominator = "1", resonanceError;
        private Resonance resonance;
        private CelestialBody resonanceBody;
        private Craft capture;
        private Target pending;
        private CancellationTokenSource cancellation;
        private Task<Result> compute;
        private Result result;
        private double wait;
        private int version, requestVersion;
        private bool comparingVab;

        private void Awake()
        {
            GameEvents.onGUIApplicationLauncherReady.Add(CreateButton);
            GameEvents.onGUIApplicationLauncherDestroyed.Add(RemoveButton);
            GameEvents.onEditorShipModified.Add(ShipChanged);
            GameEvents.onHideUI.Add(Hide);
            GameEvents.onShowUI.Add(Show);
        }

        private void Start() => CreateButton();

        private void OnDestroy()
        {
            GameEvents.onGUIApplicationLauncherReady.Remove(CreateButton);
            GameEvents.onGUIApplicationLauncherDestroyed.Remove(RemoveButton);
            GameEvents.onEditorShipModified.Remove(ShipChanged);
            GameEvents.onHideUI.Remove(Hide);
            GameEvents.onShowUI.Remove(Show);
            ClearPayloadSelection();
            SetLock(false);
            RemoveButton();
            styles?.Destroy();
            chart.Destroy();
            CancelStageSizing();
            if (capture != null) capture.Dispose();
            if (cancellation == null) return;
            var running = cancellation;
            running.Cancel();
            compute.ContinueWith(_ => running.Dispose(), TaskScheduler.Default);
        }

        private void CreateButton()
        {
            if (launcher != null || ApplicationLauncher.Instance == null || !ApplicationLauncher.Ready) return;
            icon = new Texture2D(38, 38, TextureFormat.RGBA32, false);
            for (int y = 0; y < 38; y++)
            for (int x = 0; x < 38; x++)
            {
                var axis = (x == 7 && y >= 7 && y <= 31) || (y == 7 && x >= 7 && x <= 32);
                var path = x >= 8 && x <= 31 && Math.Abs(y - (27 - .12 * (x - 20) * (x - 20))) < 1.35;
                icon.SetPixel(x, y, path ? new Color(.43f, .89f, .77f) : axis ? Color.white : Color.clear);
            }
            icon.Apply();
            launcher = ApplicationLauncher.Instance.AddModApplication(() =>
            {
                open = true;
                if (view != View.Stages || hidden) return;
                HighlightPayload();
            }, Close, null, null, null, null,
                ApplicationLauncher.AppScenes.VAB, icon);
        }

        private void RemoveButton()
        {
            if (launcher != null && ApplicationLauncher.Instance != null)
                ApplicationLauncher.Instance.RemoveModApplication(launcher);
            launcher = null;
            if (icon != null) Destroy(icon);
            icon = null;
        }

        private void Close() { open = false; StopPayloadPick(); UnhighlightPayload(); SetLock(false); }
        private void Hide() { hidden = true; StopPayloadPick(); UnhighlightPayload(); SetLock(false); }
        private void Show() { hidden = false; if (open && view == View.Stages) HighlightPayload(); }

        private void ShipChanged(ShipConstruct _)
        {
            version++;
            dirty = true;
            cancellation?.Cancel();
            payloadDirty = true;
            if (sizingAttempted) sizingDirty = true;
        }

        private bool Busy => captureRequested || sizingComparisonRequested || capture != null || compute != null;

        private void Update()
        {
            UpdatePayloadSelection();
            UpdateStageSizing();
            if (captureRequested || sizingComparisonRequested)
            {
                comparingVab = sizingComparisonRequested;
                captureRequested = false;
                sizingComparisonRequested = false;
                StartCapture();
            }
            if (capture != null && !capture.Running)
            {
                try
                {
                    if (requestVersion == version)
                    {
                        var vacuum = capture.Vacuum;
                        var atmosphere = capture.Atmosphere;
                        var site = capture.Site;
                        wait = capture.Wait;
                        if (comparingVab) CaptureSizingComparison(vacuum, atmosphere);
                        var powered = vacuum.Where(item => item.DeltaV >= Planner.MinimumStageDeltaV)
                            .Select(item => item.KSPStage).ToList();
                        if (powered.Count == 0) throw new InvalidOperationException("MechJeb не нашёл ступеней с тягой.");
                        if (pending.LastStage < 0)
                            pending.LastStage = powered[0];
                        else if (!powered.Contains(pending.LastStage))
                            throw new InvalidOperationException("Последняя ступень должна присутствовать в MechJeb Δv Stats.");
                        if (pending.Fixed.Concat(pending.Unguided).Any(stage => !powered.Contains(stage) || stage < pending.LastStage))
                            throw new InvalidOperationException("Проверь номера ступеней в Fixed Burn Stages и Unguided Stages.");
                        if (pending.CoastStage >= 0 && !vacuum.Any(stage => stage.KSPStage == pending.CoastStage))
                            throw new InvalidOperationException("Ступень для паузы должна присутствовать в MechJeb Δv Stats.");
                        var target = pending;
                        cancellation = new CancellationTokenSource();
                        var token = cancellation.Token;
                        SetStatus("MechJeb рассчитывает выведение…");
                        compute = Task.Run(() => Planner.Calculate(site, target, vacuum, atmosphere, token), token);
                    }
                    else SetStatus("Сборка изменилась. Запусти расчёт снова.");
                }
                catch (Exception ex) { SetError(ex); }
                finally { capture.Dispose(); capture = null; }
            }
            if (compute == null || !compute.IsCompleted) return;
            try
            {
                var completed = compute.GetAwaiter().GetResult();
                if (requestVersion == version)
                {
                    if (comparingVab) sizingVabSolution = completed;
                    else result = completed;
                    var message = completed.Simple != null ? SimpleStatus(completed.Simple)
                        : completed.Target.Ballistic ? "Баллистическая траектория рассчитана до входа на 100 км."
                        : !completed.HasFuel ? "Для расчётной траектории не хватает Δv на одной или нескольких ступенях."
                        : completed.Reached ? "Решение PSG найдено" : "Цель не достигнута в проверенных вариантах.";
                    SetStatus(message);
                    if (completed.Target.Ballistic)
                        Debug.Log($"[FlightPlanner] {message} Downrange {completed.Range / 1000:F1} km, " +
                            $"Ap {completed.Apoapsis / 1000:F2} km, Δv {completed.Required:F1} m/s.");
                    else
                        Debug.Log($"[FlightPlanner] {solvedCraft}: {message} Pe {completed.Periapsis / 1000:F2} km, " +
                            $"Ap {completed.Apoapsis / 1000:F2} km, i {completed.Inclination:F3}°, " +
                            $"Δv {completed.Required:F1}/{completed.Available:F1} m/s.");
                }
                else SetStatus("Сборка изменилась. Запусти расчёт снова.");
            }
            catch (OperationCanceledException) { SetStatus("Расчёт отменён."); }
            catch (Exception ex) { SetError(ex); }
            finally { compute = null; cancellation.Dispose(); cancellation = null; comparingVab = false; }
        }

        private void StartCapture()
        {
            if (comparingVab)
            {
                sizingVabSolution = null;
                sizingVabFuel = Array.Empty<FuelStats>();
            }
            else result = null;
            try
            {
                pending = ReadTarget();
                var ship = EditorLogic.fetch?.ship;
                requestVersion = version;
                if (!comparingVab) dirty = false;
                solvedCraft = ship?.shipName ?? "Баллистическая оценка";
                solvedLaunchSite = EditorLogic.fetch?.launchSiteName;
                if (pending.Ballistic)
                {
                    var coordinates = Craft.LaunchCoordinates();
                    var environment = SimpleCraft.Environment(coordinates.body, coordinates.latitude, coordinates.altitude);
                    var rocket = SimpleCraft.Capture(ship);
                    var target = pending;
                    cancellation = new CancellationTokenSource();
                    var token = cancellation.Token;
                    SetStatus("Подбираю Simple-профиль собственной симуляцией…");
                    compute = Task.Run(() => CalculateSimple(environment, rocket, target, token), token);
                    return;
                }
                if (ship == null || ship.parts.Count == 0) throw new InvalidOperationException("Открой ракету в VAB.");
                capture = new Craft();
                SetStatus("MechJeb моделирует расход топлива…");
                capture.Start(ship, pending);
            }
            catch (Exception ex)
            {
                if (capture != null)
                {
                    capture.Dispose();
                    capture = null;
                }
                SetError(ex);
                comparingVab = false;
            }
        }

        private void SetError(Exception ex)
        {
            SetStatus(ex.GetBaseException().Message);
            Debug.LogWarning("[FlightPlanner] " + ex);
        }

        private void SetStatus(string message)
        {
            if (comparingVab) sizingComparisonStatus = message;
            else status = message;
        }

        private Target ReadTarget()
        {
            var orbit = comparingVab || view == View.Orbit;
            if (!orbit)
                return new Target
                {
                    Range = Number(range, "Downrange", 1, 100000) * 1000,
                    MinimumAltitude = Number(minimum, "Минимальная высота", 0, 100000) * 1000,
                    Azimuth = Number(ballisticAzimuth, "Азимут", 0, 360) % 360,
                    DragArea = Number(simpleDragArea, "CdA", 0, 10000),
                    LastStage = OptionalStage(simpleLastStage, "Последняя ступень"),
                };
            var target = new Target
            {
                Inclination = Number(comparingVab ? sizingInc : inc, "Наклонение", 0, 180),
                DragArea = Number(dragArea, "Площадь", 0, 10000), QAlpha = Number(qAlpha, "Qα", 100, 10000),
                LastStage = OptionalStage(lastStage, "Последняя ступень"),
                CoastStage = OptionalStage(coast, "Пауза перед ступенью"),
                Fixed = StageList(fixedStages), Unguided = StageList(unguided),
                MaxCoast = Number(maxCoast, "Максимальная пауза", 0, 3600),
            };
            target.CoastLocation = target.CoastStage < 0 ? -1 : 0;
            var periKm = Number(comparingVab ? sizingPe : peri, "Перигей", 0, double.MaxValue / 1000);
            target.Periapsis = periKm * 1000;
            target.Apoapsis = Number(comparingVab ? sizingAp : apo, "Апогей", periKm, double.MaxValue / 1000) * 1000;
            var longitude = comparingVab ? sizingLan : lan;
            if (!string.IsNullOrWhiteSpace(longitude)) target.Lan = Number(longitude, "LAN", 0, 360) % 360;
            return target;
        }

        private static double Number(string input, string label, double min, double max)
        {
            if (!TryNumber(input, min, max, out var value))
                throw new ArgumentException(label + " — допустимо " + min + "–" + max + ".");
            return value;
        }

        private static bool TryNumber(string input, double min, double max, out double value) =>
            double.TryParse(input.Trim().Replace(',', '.'), NumberStyles.Float, Invariant, out value) &&
            value >= min && value <= max;

        private static int OptionalStage(string input, string label)
        {
            if (string.IsNullOrWhiteSpace(input)) return -1;
            if (!int.TryParse(input, out var stage) || stage < 0) throw new ArgumentException(label + " — нужен номер ступени.");
            return stage;
        }

        private static List<int> StageList(string input) => input.Split(new[] { ',', ';', ' ' },
            StringSplitOptions.RemoveEmptyEntries).Select(item => OptionalStage(item, "Номера ступеней")).Distinct().ToList();

        private void OnGUI()
        {
            if (!open || hidden) return;
            var skin = GUI.skin;
            var enabled = GUI.enabled;
            try
            {
                if (HighLogic.Skin != null) GUI.skin = HighLogic.Skin;
                if (styles == null || styledSkin != GUI.skin)
                {
                    styles?.Destroy();
                    styledSkin = GUI.skin;
                    styles = new WindowStyles(styledSkin);
                }
                window.width = Math.Min(750, Screen.width - 16);
                window.height = Math.Min(view == View.Ballistic ? 750 : view == View.Stages ? 610 : 500, Screen.height - 30);
                window.x = Mathf.Clamp(window.x, 0, Math.Max(0, Screen.width - window.width));
                window.y = Mathf.Clamp(window.y, 0, Math.Max(0, Screen.height - window.height));
                window = GUILayout.Window(GetInstanceID(), window, DrawWindow, GUIContent.none, styles.Frame,
                    GUILayout.Width(window.width), GUILayout.Height(window.height));
                SetLock(window.Contains(Event.current.mousePosition));
            }
            finally
            {
                GUI.skin = skin;
                GUI.enabled = enabled;
            }
        }

        private void SetLock(bool value)
        {
            if (value == locked) return;
            locked = value;
            if (value) InputLockManager.SetControlLock(ControlTypes.EDITOR_LOCK, LockName);
            else InputLockManager.RemoveControlLock(LockName);
        }

        private void DrawWindow(int _)
        {
            var body = Craft.LaunchBody();
            GUILayout.BeginVertical(styles.Header, GUILayout.Height(55));
            GUILayout.Label("Планировщик траектории", styles.Title);
            GUILayout.Label(string.Join("  ·  ", new[] { EditorLogic.fetch?.ship?.shipName, "VAB",
                body?.bodyName }.Where(label => !string.IsNullOrEmpty(label))), styles.Note);
            GUILayout.EndVertical();
            GUI.enabled = !Busy;
            GUILayout.BeginVertical(styles.Tabs);
            GUILayout.BeginHorizontal();
            for (int i = 0; i < Modes.Length; i++)
            {
                if (i == 2 && window.width < 530)
                {
                    GUILayout.EndHorizontal();
                    GUILayout.Space(4);
                    GUILayout.BeginHorizontal();
                }
                var selected = (View)i;
                if (GUILayout.Button(Modes[i], view == selected ? styles.Selected : styles.Tab,
                    GUILayout.ExpandWidth(window.width < 480)) && selected != view)
                {
                    StopPayloadPick();
                    if (view == View.Stages) UnhighlightPayload();
                    view = selected;
                    if (view == View.Stages) HighlightPayload();
                    result = null;
                    status = null;
                    scroll = Vector2.zero;
                }
                GUILayout.Space(4);
            }
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();
            GUILayout.EndVertical();
            scroll = GUILayout.BeginScrollView(scroll);
            if (view == View.Resonance) DrawResonance(body);
            else if (view == View.Stages) DrawStageSizing();
            else DrawAscent(body);
            GUILayout.EndScrollView();
            GUI.DragWindow(new Rect(0, 0, window.width, 55));
        }

        private bool Stacked => window.width < 580;
        private float LeftPanelFraction => view == View.Stages ? .35f : .40f;

        private void BeginPanels()
        {
            if (Stacked) GUILayout.BeginVertical();
            else GUILayout.BeginHorizontal();
            GUILayout.BeginVertical(styles.Panel, Stacked ? GUILayout.ExpandWidth(true) : GUILayout.Width(window.width * LeftPanelFraction));
            GUILayout.Label("Цель", styles.Heading);
            GUILayout.Space(8);
        }

        private void NextPanel(string title = "Результат", string note = null)
        {
            GUILayout.EndVertical();
            if (Stacked) Rule();
            else TrajectoryChart.Paint(GUILayoutUtility.GetRect(1, 0, GUILayout.Width(1), GUILayout.ExpandHeight(true)), WindowStyles.Divider);
            GUILayout.BeginVertical(styles.Panel, GUILayout.ExpandWidth(true));
            GUILayout.BeginHorizontal();
            GUILayout.Label(title, styles.Heading, GUILayout.ExpandWidth(false));
            GUILayout.FlexibleSpace();
            if (note != null) GUILayout.Label(note, styles.Note, GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();
            GUILayout.Space(7);
        }

        private void EndPanels()
        {
            GUILayout.EndVertical();
            if (Stacked) GUILayout.EndVertical();
            else GUILayout.EndHorizontal();
        }

        private void DrawAscent(CelestialBody body)
        {
            if (view == View.Ballistic) { DrawSimpleAscent(); return; }
            BeginPanels();
            Pair("Перигей, км", ref peri, "Апогей, км", ref apo);
            Pair("Наклонение, °", ref inc, "LAN, ° (необяз.)", ref lan);
            DrawOrbitalSpeed(body);
            Rule();
            advanced = Disclosure(advanced, "Ступени и настройки MechJeb");
            if (advanced)
            {
                Field("Последняя ступень", ref lastStage);
                Field("Fixed Burn Stages", ref fixedStages);
                Field("Unguided Stages", ref unguided);
                Field("Пауза перед ступенью", ref coast);
                if (!string.IsNullOrEmpty(coast)) Field("Макс. пауза, с", ref maxCoast);
                Field("Площадь CdA / 0,5, м²", ref dragArea);
                Field("Qα, Па·рад", ref qAlpha);
            }
            GUILayout.Space(8);
            if (GUILayout.Button("Рассчитать траекторию", styles.Primary, GUILayout.ExpandWidth(false))) captureRequested = true;
            GUI.enabled = true;
            if (compute != null && GUILayout.Button("Отменить", styles.Button, GUILayout.ExpandWidth(false))) cancellation.Cancel();
            NextPanel();
            if (!string.IsNullOrEmpty(status)) GUILayout.Label(status, styles.Note);
            if (result != null && !result.Target.Ballistic)
            {
                if (dirty) GUILayout.Label("Параметры изменены. Показан предыдущий расчёт.", styles.Note);
                DrawResult(result);
                if (!dirty && !Busy && result.MatchedOrbit && solvedLaunchSite == EditorLogic.fetch?.launchSiteName &&
                    GUILayout.Button("Использовать расход PSQP для подбора", styles.Button, GUILayout.ExpandWidth(false)))
                    UseVabReference(result, solvedLaunchSite);
            }
            else
            {
                DrawChart(null);
                Metric("Требуемая Δv", "— м/с");
                Metric("Доступная Δv", "— м/с");
                Metric("Итоговая орбита", "—");
            }
            EndPanels();
        }

        private void DrawResonance(CelestialBody body)
        {
            BeginPanels();
            GUILayout.BeginVertical();
            var rotation = rotationResonance;
            if (GUILayout.Button("Фазирование спутников", rotation ? styles.Tab : styles.Selected)) rotation = false;
            GUILayout.Space(4);
            if (GUILayout.Button("Вращение тела", rotation ? styles.Selected : styles.Tab)) rotation = true;
            GUILayout.EndVertical();
            GUILayout.Space(9);
            if (rotation != rotationResonance) ClearResonance();
            rotationResonance = rotation;
            if (resonance != null && resonanceBody != body) ClearResonance();

            if (rotation)
            {
                ResonanceField("Период орбиты / период вращения", ref rotationNumerator, ref rotationDenominator);
            }
            else
            {
                if (Field("Круговая орбита, км", ref referenceAltitude)) ClearResonance();
                ResonanceField("Период разведения / круговой", ref phaseNumerator, ref phaseDenominator);
            }
            GUILayout.Space(8);
            if (GUILayout.Button("Рассчитать резонанс", styles.Primary, GUILayout.ExpandWidth(false))) CalculateResonance(body);
            NextPanel();
            if (!string.IsNullOrEmpty(resonanceError)) GUILayout.Label(resonanceError, styles.Note);
            if (resonance != null)
            {
                Metric("Перигей", $"{resonance.Periapsis / 1000:F3} км");
                Metric("Апогей", $"{resonance.Apoapsis / 1000:F3} км");
                Metric("Период орбиты", Duration(resonance.Period));
                Metric(rotation ? "Период вращения тела" : "Период круговой орбиты", Duration(resonance.ReferencePeriod));
                Metric("Полный цикл", Duration(resonance.RepeatTime));
                if (!rotation)
                {
                    Metric("Позиций", resonance.Slots.ToString(Invariant));
                    Metric("Шаг за виток", $"{resonance.PhaseStep:+0.##;-0.##;0}°");
                    Metric("Δv на круговую орбиту", $"{resonance.Circularization:F1} м/с на спутник");
                }
                GUILayout.Space(8);
                if (GUILayout.Button("Задать как цель выведения", styles.Primary, GUILayout.ExpandWidth(false))) ApplyResonance();
            }
            EndPanels();
        }

        private void ResonanceField(string label, ref string numerator, ref string denominator)
        {
            GUILayout.Label(label, styles.Note);
            GUILayout.BeginHorizontal();
            var first = GUILayout.TextField(numerator, styles.Input, GUILayout.Width(76));
            GUILayout.Label(":", styles.Label, GUILayout.Width(12));
            var second = GUILayout.TextField(denominator, styles.Input, GUILayout.Width(76));
            GUILayout.EndHorizontal();
            if (first != numerator || second != denominator) ClearResonance();
            numerator = first;
            denominator = second;
        }

        private void ClearResonance()
        {
            resonance = null;
            resonanceError = null;
        }

        private void CalculateResonance(CelestialBody body)
        {
            ClearResonance();
            try
            {
                if (body == null) throw new InvalidOperationException("Параметры тела пока недоступны.");
                var first = RatioPart(rotationResonance ? rotationNumerator : phaseNumerator);
                var second = RatioPart(rotationResonance ? rotationDenominator : phaseDenominator);
                resonance = rotationResonance
                    ? Resonance.Rotation(body.Radius, body.gravParameter, body.atmosphereDepth, body.sphereOfInfluence,
                        body.rotates ? body.rotationPeriod : 0, first, second)
                    : Resonance.Phasing(body.Radius, body.gravParameter, body.atmosphereDepth, body.sphereOfInfluence,
                        Number(referenceAltitude, "Круговая орбита", 0, double.MaxValue / 1000) * 1000, first, second);
                resonanceBody = body;
            }
            catch (ArgumentException ex) { resonanceError = ex.Message; }
            catch (InvalidOperationException ex) { resonanceError = ex.Message; }
        }

        private static int RatioPart(string input)
        {
            if (!int.TryParse(input, NumberStyles.Integer, Invariant, out var value) || value <= 0)
                throw new ArgumentException("Введи отношение периодов положительными целыми числами.");
            return value;
        }

        private static string Duration(double seconds) => seconds >= 3600
            ? (seconds / 3600).ToString("F2") + " ч"
            : (seconds / 60).ToString("F2") + " мин";

        private void ApplyResonance()
        {
            peri = (resonance.Periapsis / 1000).ToString("G15", Invariant);
            apo = (resonance.Apoapsis / 1000).ToString("G15", Invariant);
            result = null;
            status = "Pe и Ap перенесены. Для оценки Δv нажми «Рассчитать».";
            view = View.Orbit;
            scroll = Vector2.zero;
        }

        private bool Field(string label, ref string value)
        {
            GUILayout.Label(label, styles.Note);
            var edited = GUILayout.TextField(value, styles.Input, GUILayout.ExpandWidth(true));
            if (edited == value) return false;
            value = edited;
            dirty = true;
            return true;
        }

        private void Pair(string firstLabel, ref string first, string secondLabel, ref string second)
        {
            var panelWidth = Stacked ? window.width - 48 : window.width * LeftPanelFraction - 39;
            var width = Math.Max(56, (panelWidth - 8) / 2);
            GUILayout.BeginHorizontal();
            GUILayout.BeginVertical(GUILayout.Width(width));
            Field(firstLabel, ref first);
            GUILayout.EndVertical();
            GUILayout.Space(8);
            GUILayout.BeginVertical(GUILayout.Width(width));
            Field(secondLabel, ref second);
            GUILayout.EndVertical();
            GUILayout.EndHorizontal();
            GUILayout.Space(6);
        }

        private void DrawOrbitalSpeed(CelestialBody body)
        {
            GUILayout.Space(3);
            GUILayout.Label("Орбитальная скорость", styles.Heading);
            if (body == null)
            {
                GUILayout.Label("Параметры центрального тела пока недоступны.", styles.Note);
                return;
            }
            if (!TryNumber(peri, 0, double.MaxValue / 1000, out var pe) ||
                !TryNumber(apo, pe, double.MaxValue / 1000, out var ap))
            {
                GUILayout.Label("Введи высоты, где апогей ≥ перигея.", styles.Note);
                return;
            }
            var speeds = OrbitalSpeed.AtApsides(body.Radius, body.gravParameter, pe * 1000, ap * 1000);
            if (pe == ap) Metric("На круговой орбите", $"{speeds.periapsis / 1000:F3} км/с");
            else
            {
                Metric("В перигее", $"{speeds.periapsis / 1000:F3} км/с");
                Metric("В апогее · минимум", $"{speeds.apoapsis / 1000:F3} км/с");
            }
            GUILayout.Label("Относительно центра тела. Δv запуска оценивается отдельно.", styles.Note);
        }

        private void Metric(string label, string value)
        {
            GUILayout.BeginHorizontal();
            GUILayout.Label(label, styles.Note, GUILayout.ExpandWidth(true));
            GUILayout.Space(8);
            GUILayout.Label(value, styles.Value, GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();
            GUILayout.Space(3);
        }

        private bool Disclosure(bool expanded, string label) =>
            GUILayout.Button((expanded ? "▾  " : "▸  ") + label, styles.Label, GUILayout.ExpandWidth(false)) ? !expanded : expanded;

        private void Rule()
        {
            GUILayout.Space(7);
            TrajectoryChart.Paint(GUILayoutUtility.GetRect(0, 1, GUILayout.ExpandWidth(true)), WindowStyles.Divider);
            GUILayout.Space(7);
        }

        private void DrawResult(Result value)
        {
            DrawChart(value);
            Metric("Итоговая орбита", $"{value.Periapsis / 1000:F1} × {value.Apoapsis / 1000:F1} км");
            Metric("Наклонение · LAN", $"{value.Inclination:F2}° · {value.Lan:F2}°");
            Metric("Время выведения", Duration(value.Seconds));
            if (value.Target.Lan.HasValue) Metric("До окна на момент расчёта", Duration(wait));
            Metric("Требуемая Δv", $"{value.Required:F0} м/с");
            Metric("Доступная Δv", $"{value.Available:F0} м/с");
            var delta = value.Available - value.Required;
            Metric(delta >= 0 ? "Суммарный запас Δv" : "Дефицит Δv", $"{Math.Abs(delta):F0} м/с");
            if (value.PropellantDeficit > 1) Metric("Дефицит топлива", $"{value.PropellantDeficit:F0} кг");
            Rule();
            stageDetails = Disclosure(stageDetails, "Расход Δv по ступеням");
            if (!stageDetails) return;
            foreach (var stage in value.Stages)
                Metric($"Ступень {stage.Stage}", $"{stage.Used:F0} / {stage.Available:F0} м/с  ·  {stage.Seconds:F1} с");
        }

        private void DrawChart(Result value)
        {
            chart.Draw(GUILayoutUtility.GetRect(100, 174, GUILayout.ExpandWidth(true)), value, view == View.Orbit, styles);
            GUILayout.Space(4);
        }
    }
}
