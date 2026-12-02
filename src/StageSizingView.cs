using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using MechJebLib.FuelFlowSimulation;
using UnityEngine;

namespace FlightPlanner
{
    public sealed partial class EditorWindow
    {
        private static readonly Color[] StageColors =
        {
            WindowStyles.Curve, new Color32(113, 152, 171, 255), new Color32(197, 166, 115, 255),
        };
        private static readonly string[][] StageNames =
        {
            new[] { "Стартовая", "Разгон и выведение" },
            new[] { "Стартовая", "Разгонная", "Орбитальная" },
        };
        private string sizingPayload = "100", sizingPe = "400", sizingAp = "1600", sizingInc = "90", sizingReserve = "5", sizingLan = "";
        private string sizingPayloadDiameter = "0", sizingPayloadHeight = "0", sizingHardwareMass = "0";
        private string sizingError;
        private bool sizingAttempted, sizingDirty, sizingRequested;
        private StageSizing sizing;
        private TankSizing.Rules sizingTanks;
        private RealFuelsTanks.EditorTank[] editorTanks = Array.Empty<RealFuelsTanks.EditorTank>();
        private CancellationTokenSource sizingCancellation;
        private Task<SizingTrajectory.Selection> sizingTask;
        private string sizingSite;
        private readonly int[] selectedOption = new int[2];
        private int selectedScheme = 1, selectedStage = 2;
        private string sizingVab;
        private readonly Dictionary<StageSizing.Scheme, (Result result, string error)> sizingTrajectories =
            new Dictionary<StageSizing.Scheme, (Result result, string error)>();
        private Result sizingVabReference;
        private int sizingVabReferenceVersion;
        private ShipConstruct sizingVabReferenceShip;
        private uint sizingVabReferenceShipId;
        private string sizingVabReferenceSite;
        private string[] sizingVabReferenceProfile;
        private double? sizingReferenceDeltaV;
        private double sizingReserveRate;
        private bool sizingComparisonRequested, sizingComparisonDirty;
        private string sizingComparisonStatus, sizingComparisonSite;
        private int sizingComparisonVersion;
        private string[] sizingComparisonProfile;
        private Result sizingVabSolution;
        private FuelStats[] sizingVabFuel = Array.Empty<FuelStats>();

        private void DrawStageSizing()
        {
            if (!sizingAttempted) sizingRequested = true;
            else if (sizingSite != EditorLogic.fetch?.launchSiteName) sizingDirty = true;

            BeginPanels();
            var oldInputs = (sizingPayload, sizingPe, sizingAp, sizingInc, sizingReserve, sizingLan);
            var oldOrbit = (sizingPe, sizingAp, sizingInc, sizingLan);
            var oldGeometry = (sizingPayloadDiameter, sizingPayloadHeight, sizingHardwareMass);
            GUILayout.Label("Полезная нагрузка", styles.Heading);
            DrawPayloadSelection();
            var fromVab = payloadParts.Length > 0;
            if (!fromVab) Field("Масса ПН, кг", ref sizingPayload);
            GUILayout.Space(6);
            Pair("Перигей, км", ref sizingPe, "Апогей, км", ref sizingAp);
            Pair("Наклонение, °", ref sizingInc, "Запас Δv, %", ref sizingReserve);
            Field("LAN, ° (опц.)", ref sizingLan);
            if (!fromVab) Pair("Ширина ПН, м", ref sizingPayloadDiameter, "Высота ПН, м", ref sizingPayloadHeight);
            Field("Прочие сухие детали на ступень, кг", ref sizingHardwareMass);
            if (!oldInputs.Equals((sizingPayload, sizingPe, sizingAp, sizingInc, sizingReserve, sizingLan)) ||
                !oldGeometry.Equals((sizingPayloadDiameter, sizingPayloadHeight, sizingHardwareMass)))
            {
                sizingError = null;
                sizingDirty = true;
            }
            if (!oldOrbit.Equals((sizingPe, sizingAp, sizingInc, sizingLan))) sizingComparisonDirty = true;
            GUILayout.Space(4);
            if (GUILayout.Button("Сравнить варианты", styles.Primary, GUILayout.ExpandWidth(false)))
                sizingRequested = true;
            if (GUILayout.Button("Сверить со сборкой VAB", styles.Button, GUILayout.ExpandWidth(false)))
            {
                StopPayloadPick();
                sizingComparisonRequested = true;
            }
            GUILayout.Space(6);
            Rule();
            GUILayout.Label("Ракетные двигатели из исследованных технологий", styles.Label);
            GUILayout.Label("С купленными и доступными к покупке конфигурациями", styles.Note);
            var pad = sizingTanks?.Pad;
            if (pad?.Name != null)
                GUILayout.Label($"{pad.Name} · {pad.MinMass / 1000:N1}–{pad.MaxMass / 1000:N1} т · " +
                    $"Ø {pad.Diameter:N1} м · высота {pad.Height:N1} м", styles.Note);
            else if (pad != null)
                GUILayout.Label("Нет данных об активном стартовом комплексе.", styles.Note);
            if (sizingVab != null) GUILayout.Label(sizingVab, styles.Note);
            if (sizingTanks != null && (sizingTanks.PayloadHeight == 0 || sizingTanks.PayloadDiameter == 0))
                GUILayout.Label("Укажи размеры ПН, чтобы включить её в проверку габаритов.", styles.Note);
            if (!string.IsNullOrEmpty(sizingError)) GUILayout.Label(sizingError, styles.Note);
            else if (sizingTask != null || sizingRequested) GUILayout.Label("Подбираю ступени и проверяю траектории в MechJeb PSQP…", styles.Note);
            else if (sizingDirty) GUILayout.Label("Показан предыдущий подбор. Нажми «Сравнить варианты», чтобы учесть изменения.", styles.Note);
            if (sizing != null) GUILayout.Label($"Конфигураций в расчёте · {sizing.EngineCount:N0}", styles.Note);
            if (editorTanks.Length > 0)
            {
                GUILayout.Space(6);
                Rule();
                GUILayout.Label("Баки открытой сборки", styles.Heading);
                foreach (var tank in editorTanks)
                {
                    var spec = tank.Tank;
                    GUILayout.Label($"{spec.Part} · {spec.Name}", styles.Label);
                    GUILayout.Label($"Ø {spec.Diameter:N2} × {spec.Length:N2} м · {tank.UsableVolume:N0} л полезного объёма", styles.Note);
                    GUILayout.Label($"Сухая масса · RF {tank.CalculatedMass:N2} кг · VAB {spec.DryMass:N2} кг", styles.Note);
                    if (spec.Tooled.HasValue)
                        GUILayout.Label(spec.Tooled.Value ? "Размер освоен" : "Размер без оснастки", styles.Note);
                }
            }

            NextPanel("Сравнение схем", "Предварительная оценка");
            DrawSizingComparison();
            if (sizing != null)
            {
                if (sizingReferenceDeltaV.HasValue)
                {
                    GUILayout.BeginVertical(styles.Inset);
                    GUILayout.Label("Исходный расход PSQP сборки VAB", styles.Heading);
                    DrawSizingBudget(sizingReferenceDeltaV.Value);
                    if (sizingVabReferenceVersion != version)
                        GUILayout.Label("Расход PSQP рассчитан до изменений сборки.", styles.Note);
                    GUILayout.EndVertical();
                }
                DrawScheme(sizing.TwoStageOptions, 0, "Две ступени");
                DrawScheme(sizing.ThreeStageOptions, 1, "Три ступени");
                var options = selectedScheme == 0 ? sizing.TwoStageOptions : sizing.ThreeStageOptions;
                if (sizing.EngineCount > 0 && sizing.TwoStageOptions.Length == 0 && sizing.ThreeStageOptions.Length == 0)
                    GUILayout.Label("В проверенном диапазоне не найдено схем с подходящими двигателями и баками.", styles.Note);
                if (options.Length > 0)
                {
                    var active = options[selectedOption[selectedScheme]];
                    sizingTrajectories.TryGetValue(active, out var solved);
                    var leg = solved.result?.Stages.FirstOrDefault(item => item.Stage == active.Stages.Length - selectedStage - 1);
                    DrawStageDetail(active.Stages[selectedStage], leg);
                }
            }
            EndPanels();
        }

        private void CaptureSizingComparison(List<FuelStats> vacuum, List<FuelStats> atmosphere)
        {
            sizingComparisonDirty = false;
            sizingComparisonVersion = requestVersion;
            sizingComparisonSite = solvedLaunchSite;
            sizingComparisonProfile = VabReferenceProfile();
            sizingVabFuel = vacuum.Where(stage => stage.DeltaV >= Planner.MinimumStageDeltaV).Reverse().ToArray();
            foreach (var stage in sizingVabFuel)
            {
                var asl = atmosphere.FirstOrDefault(item => item.KSPStage == stage.KSPStage && item.MaxThrust > 0);
                Debug.Log($"[FlightPlanner] {solvedCraft} VAB Δv Stats, stage {stage.KSPStage}: " +
                    $"{stage.StartMass:F3} → {stage.EndMass:F3} t, {stage.DeltaV:F1} m/s vac; {asl?.DeltaV:F1} m/s ASL.");
            }
        }

        private bool SizingComparisonCurrent => sizingVabFuel.Length > 0 && !sizingComparisonDirty &&
            sizingComparisonVersion == version && sizingComparisonSite == EditorLogic.fetch?.launchSiteName &&
            sizingComparisonProfile.SequenceEqual(VabReferenceProfile());

        private void DrawSizingComparison()
        {
            if (sizingComparisonStatus == null) return;
            GUILayout.BeginVertical(styles.Inset);
            GUILayout.Label("Фактическая сборка VAB", styles.Heading);
            GUILayout.Label(sizingComparisonStatus, styles.Note);
            if (sizingVabFuel.Length > 0 && !SizingComparisonCurrent)
                GUILayout.Label("Показана предыдущая сверка VAB.", styles.Note);
            if (sizingVabFuel.Length > 0)
                Metric("Доступно в вакууме · MechJeb", $"{sizingVabFuel.Sum(stage => stage.DeltaV):N0} м/с");
            if (sizingVabSolution?.MatchedOrbit == true)
            {
                Metric("Расход / доступно по PSQP", $"{sizingVabSolution.Required:N0} / {sizingVabSolution.Available:N0} м/с");
                if (SizingComparisonCurrent && GUILayout.Button("Использовать расход PSQP для подбора", styles.Button))
                    UseVabReference(sizingVabSolution, sizingComparisonSite);
            }
            foreach (var stage in sizingVabFuel)
            {
                Metric($"Ступень KSP {stage.KSPStage} · в вакууме", $"{stage.DeltaV:N0} м/с");
                GUILayout.Label($"До и после горения · {stage.StartMass:N2} → {stage.EndMass:N2} т", styles.Note);
                var leg = sizingVabSolution?.Stages.FirstOrDefault(item => item.Stage == stage.KSPStage);
                if (leg != null) Metric("Расход / доступно по PSQP", $"{leg.Used:N0} / {leg.Available:N0} м/с");
            }
            GUILayout.EndVertical();
        }

        private string[] VabReferenceProfile() => new[] { dragArea, qAlpha, lastStage, fixedStages, unguided, coast, maxCoast };

        private void UseVabReference(Result solved, string launchSite)
        {
            if (sizingVabSolution != solved) sizingComparisonDirty = true;
            sizingVabReference = solved;
            sizingVabReferenceVersion = version;
            sizingVabReferenceShip = EditorLogic.fetch?.ship;
            sizingVabReferenceShipId = sizingVabReferenceShip?.persistentId ?? 0;
            sizingVabReferenceSite = launchSite;
            sizingVabReferenceProfile = VabReferenceProfile();
            sizingPe = (solved.Target.Periapsis / 1000).ToString("R", Invariant);
            sizingAp = (solved.Target.Apoapsis / 1000).ToString("R", Invariant);
            sizingInc = solved.Target.Inclination.ToString("R", Invariant);
            sizingLan = solved.Target.Lan?.ToString("R", Invariant) ?? "";
            view = View.Stages;
            scroll = Vector2.zero;
            HighlightPayload();
            sizingRequested = true;
        }

        private double? ReferenceDeltaV(Target target)
        {
            var previous = sizingVabReference?.Target;
            var ship = EditorLogic.fetch?.ship;
            var sameShip = ship != null && (ship == sizingVabReferenceShip ||
                (sizingVabReferenceShipId != 0 && ship.persistentId == sizingVabReferenceShipId));
            if (previous == null || !sameShip || sizingVabReferenceSite != sizingSite ||
                !sizingVabReferenceProfile.SequenceEqual(VabReferenceProfile())) return null;
            return Math.Abs(previous.Periapsis - target.Periapsis) < 1e-6 &&
                Math.Abs(previous.Apoapsis - target.Apoapsis) < 1e-6 && previous.Inclination == target.Inclination &&
                previous.Lan == target.Lan ? (double?)sizingVabReference.Required : null;
        }

        private void DrawSizingBudget(double required)
        {
            var reserve = StageSizing.ReserveDeltaV(required, sizingReserveRate);
            Metric("Расход PSQP", $"{required:N1} м/с");
            Metric($"Запас {sizingReserveRate:0.##}%", $"+{reserve:N1} м/с");
        }

        private void CancelStageSizing()
        {
            sizingTrajectories.Clear();
            if (sizingCancellation == null) return;
            var cancellation = sizingCancellation;
            sizingCancellation = null;
            cancellation.Cancel();
            sizingTask.ContinueWith(_ => cancellation.Dispose(), TaskScheduler.Default);
            sizingTask = null;
        }

        private void UpdateStageSizing()
        {
            if (sizingRequested)
            {
                sizingRequested = false;
                CalculateStageSizing();
            }
            if (sizingTask == null || !sizingTask.IsCompleted) return;
            try
            {
                var selection = sizingTask.GetAwaiter().GetResult();
                sizing = selection.Sizing;
                foreach (var profile in selection.Profiles) sizingTrajectories.Add(profile.Key, profile.Value);
                selectedOption[0] = selectedOption[1] = 0;
                if (sizing.EngineCount == 0) sizingError = "В открытых технологиях нет двигателей с данными для расчёта.";
                if (sizing.ThreeStageOptions.Length == 0 && sizing.TwoStageOptions.Length > 0)
                {
                    selectedScheme = 0;
                    selectedStage = Math.Min(selectedStage, 1);
                }
                else if (sizing.TwoStageOptions.Length == 0 && sizing.ThreeStageOptions.Length > 0 && selectedScheme == 0)
                {
                    selectedScheme = 1;
                    selectedStage = 2;
                }
            }
            catch (ArgumentException ex) { sizingError = ex.Message; }
            catch (Exception ex)
            {
                sizingError = "Не удалось рассчитать варианты ступеней.";
                Debug.LogException(ex);
            }
            finally
            {
                sizingTask = null;
                sizingCancellation.Dispose();
                sizingCancellation = null;
            }
        }

        private void CalculateStageSizing()
        {
            CancelStageSizing();
            RefreshPayloadSelection();
            sizingAttempted = true;
            sizingDirty = false;
            sizingSite = EditorLogic.fetch?.launchSiteName;
            sizing = null;
            sizingTanks = null;
            sizingVab = null;
            sizingReferenceDeltaV = null;
            editorTanks = Array.Empty<RealFuelsTanks.EditorTank>();
            sizingError = null;
            try
            {
                var site = Craft.LaunchCoordinates();
                var ship = EditorLogic.fetch?.ship;
                if (ship?.parts.Count > 0)
                {
                    ship.GetShipMass(out var dry, out var propellant);
                    var size = ShipConstruction.CalculateCraftSize(ship);
                    sizingVab = $"VAB · сухая {dry:N3} т · заправленная {dry + propellant:N3} т · " +
                        $"{size.x:N2} × {size.y:N2} × {size.z:N2} м";
                }
                var pe = Number(sizingPe, "Перигей", 0, double.MaxValue / 1000);
                var ap = Number(sizingAp, "Апогей", pe, double.MaxValue / 1000);
                var fromVab = payloadParts.Length > 0;
                var payload = fromVab ? payloadMass : Number(sizingPayload, "Масса нагрузки", .001, double.MaxValue);
                var inclination = Number(sizingInc, "Наклонение", 0, 180);
                var reserve = Number(sizingReserve, "Запас Δv", 0, 100);
                sizingReserveRate = reserve;
                var trajectorySite = Craft.ReadSite(site.body, site.latitude, site.longitude, site.altitude);
                var target = new Target
                {
                    Periapsis = pe * 1000, Apoapsis = ap * 1000, Inclination = inclination,
                    Lan = string.IsNullOrWhiteSpace(sizingLan) ? (double?)null : Number(sizingLan, "LAN", 0, 360) % 360,
                    DragArea = Number(dragArea, "Площадь", 0, 10000), QAlpha = Number(qAlpha, "Qα", 100, 10000),
                };
                target.MaxCoast = Number(maxCoast, "Максимальная пауза", 0, 3600);
                Craft.AlignToPlane(trajectorySite, target);
                var referenceDeltaV = ReferenceDeltaV(target);
                sizingReferenceDeltaV = referenceDeltaV;
                var tanks = RealFuelsTanks.Read(out editorTanks);
                tanks.PayloadDiameter = fromVab ? Math.Max(payloadSize.x, payloadSize.z) :
                    Number(sizingPayloadDiameter, "Ширина полезной нагрузки", 0, double.MaxValue);
                tanks.PayloadHeight = fromVab ? payloadSize.y :
                    Number(sizingPayloadHeight, "Высота полезной нагрузки", 0, double.MaxValue);
                tanks.OtherDryMass = Number(sizingHardwareMass, "Сухая масса прочих деталей", 0, double.MaxValue);
                sizingTanks = tanks;
                var radius = site.body.Radius;
                var mu = site.body.gravParameter;
                var atmosphere = site.body.atmosphereDepth;
                var sphere = site.body.sphereOfInfluence;
                var rotation = site.body.rotates ? site.body.rotationPeriod : 0;
                var altitude = site.altitude;
                var latitude = site.latitude;
                var engines = StageEngineCatalog.Read();
                sizingCancellation = new CancellationTokenSource();
                var token = sizingCancellation.Token;
                sizingTask = Task.Run(() => SizingTrajectory.Optimize(trajectorySite, target, reserve, referenceDeltaV,
                    budget => StageSizing.Estimate(payload, radius, mu, atmosphere, sphere, rotation, altitude, latitude,
                        target.Periapsis, target.Apoapsis, inclination, reserve, engines, tanks, token, budget), token), token);
            }
            catch (ArgumentException ex) { sizingError = ex.Message; }
            catch (InvalidOperationException ex) { sizingError = ex.Message; }
            catch (Exception ex)
            {
                sizingError = "Не удалось прочитать данные RealFuels или RP‑1.";
                Debug.LogException(ex);
            }
        }

        private void DrawScheme(StageSizing.Scheme[] options, int schemeIndex, string name)
        {
            GUILayout.Space(8);
            GUILayout.BeginHorizontal();
            GUILayout.Label(name, styles.Heading);
            GUILayout.FlexibleSpace();
            if (options.Length > 0) GUILayout.Label("Стартовая масса", styles.Note);
            GUILayout.EndHorizontal();
            if (options.Length == 0)
            {
                GUILayout.Label("Для этого бюджета Δv не найден вариант с подходящими двигателями и баками.", styles.Note);
                Rule();
                return;
            }
            GUILayout.Space(4);
            GUILayout.BeginHorizontal();
            for (int i = 0; i < options.Length; i++)
            {
                if (i > 0) GUILayout.Space(5);
                var selected = selectedOption[schemeIndex] == i;
                var hasViolation = options[i].PadViolations.Length > 0;
                var style = hasViolation ? (selected ? styles.PadWarningSelected : styles.PadWarningTab)
                    : (selected ? styles.Selected : styles.Tab);
                var mass = $"{options[i].LaunchMass / 1000:N2} т";
                if (GUILayout.Button(hasViolation ? $"! {mass}" : mass, style, GUILayout.ExpandWidth(false)))
                {
                    selectedOption[schemeIndex] = i;
                    if (selectedScheme != schemeIndex) selectedStage = 0;
                    selectedScheme = schemeIndex;
                }
            }
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();
            GUILayout.Space(5);
            var scheme = options[selectedOption[schemeIndex]];
            sizingTrajectories.TryGetValue(scheme, out var trajectory);
            var vacuum = scheme.Stages.Sum(stage => stage.AvailableDeltaV(stage.Motor.VacuumIsp));
            Metric("Доступно в вакууме · схема", $"{vacuum:N0} м/с");
            if (SizingComparisonCurrent)
            {
                var difference = vacuum - sizingVabFuel.Sum(stage => stage.DeltaV);
                var relative = $"{difference:+#,0;-#,0;0} м/с";
                if (difference < -1) GUILayout.Label($"{relative} относительно сборки VAB по вакуумной Δv.", styles.PadWarning);
                else Metric("Разница со сборкой VAB", relative);
            }
            var solved = trajectory.result;
            if (solved != null)
            {
                if (solved.MatchedOrbit)
                {
                    DrawSizingBudget(solved.Required);
                    Metric("Остаток Δv последней ступени", $"{Math.Max(0, solved.TerminalReserve):N1} м/с");
                    if (solved.HasFuel && !SizingTrajectory.HasReserve(solved, sizingReserveRate))
                        GUILayout.Label("Схема не обеспечивает заданный запас Δv.", styles.PadWarning);
                }
                if (solved.Reached && !SizingTrajectory.WithinRatedBurn(scheme, solved))
                    GUILayout.Label("Профиль превышает лимит горения TestFlight.", styles.PadWarning);
                if (solved.Reached && !SizingTrajectory.HasRatedBurnTimes(scheme))
                    GUILayout.Label("Для части двигателей длительность горения TestFlight неизвестна.", styles.PadWarning);
                if (!solved.Reached) GUILayout.Label(solved.HasFuel ? "PSQP не подтвердил орбиту." :
                    "По профилю PSQP не хватает топлива.", styles.PadWarning);
            }
            else if (trajectory.error != null) GUILayout.Label("PSQP · " + trajectory.error, styles.PadWarning);
            var stack = scheme.Stages[0];
            GUILayout.Label($"Ширина {stack.StackWidth:N2} м · высота {stack.StackHeight:N2} м · " +
                $"баков с новой оснасткой {stack.NewTooling:N0}", styles.Note);
            if (scheme.PadViolations.Length > 0)
            {
                GUILayout.Label($"! За пределами лимитов · {sizingTanks.Pad.Name}", styles.PadWarning);
                foreach (var issue in scheme.PadViolations)
                {
                    var comparison = issue.BelowMinimum ? "<" : ">";
                    GUILayout.Label($"{issue.Label} · {issue.Actual:N2} {issue.Unit} {comparison} {issue.Limit:N2} {issue.Unit}",
                        styles.PadWarning);
                }
            }
            var bar = GUILayoutUtility.GetRect(0, 6, GUILayout.ExpandWidth(true), GUILayout.Height(6));
            var position = bar.x;
            var total = solved?.Required ?? 0;
            for (int i = 0; i < scheme.Stages.Length; i++)
            {
                var used = solved?.Stages.FirstOrDefault(leg => leg.Stage == scheme.Stages.Length - i - 1)?.Used;
                var width = total > 0 ? (float)(bar.width * (used ?? 0) / total) : 0;
                TrajectoryChart.Paint(new Rect(position, bar.y, Math.Max(0, width - 2), bar.height), StageColors[i]);
                position += width;
            }
            for (int i = 0; i < scheme.Stages.Length; i++)
            {
                var selected = selectedScheme == schemeIndex && selectedStage == i;
                var rowStyle = selected ? styles.ActiveStageRow : styles.StageRow;
                var row = GUILayoutUtility.GetRect(GUIContent.none, rowStyle, GUILayout.ExpandWidth(true));
                if (GUI.Button(row, GUIContent.none, rowStyle))
                {
                    selectedScheme = schemeIndex;
                    selectedStage = i;
                }
                if (selected) TrajectoryChart.Paint(new Rect(row.x, row.y, 2, row.height), WindowStyles.Curve);
                GUI.Label(new Rect(row.x + 7, row.y + 3, Math.Max(0, row.width - 109), 17),
                    $"{i + 1} · {StageNames[schemeIndex][i]}", styles.Label);
                GUI.Label(new Rect(row.x + 7, row.y + 20, Math.Max(0, row.width - 14), 17),
                    StageMotor(scheme.Stages[i]), styles.Note);
                var used = solved?.Stages.FirstOrDefault(leg => leg.Stage == scheme.Stages.Length - i - 1)?.Used;
                GUI.Label(new Rect(row.xMax - 108, row.y + 3, 101, row.height - 3),
                    used.HasValue ? $"{used:N0} м/с" : "— м/с", styles.Value);
            }
            Rule();
        }

        private void DrawStageDetail(StageSizing.Stage stage, Leg leg)
        {
            GUILayout.BeginVertical(styles.Inset);
            GUILayout.BeginHorizontal();
            GUILayout.Label($"{selectedStage + 1} · {StageNames[selectedScheme][selectedStage]} · {StageMotor(stage)}", styles.Heading);
            GUILayout.FlexibleSpace();
            var purchase = stage.Motor.Purchased == true ? "Куплен" :
                stage.Motor.Purchased == false ? "Доступен к покупке" : "Покупка неизвестна";
            GUILayout.Label(purchase, styles.Note, GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();
            GUILayout.Label(stage.Motor.Propellants, styles.Note);
            if (stage.Tank != null)
            {
                var tank = stage.Tank;
                var volume = tank.Volume(stage.PropellantMass);
                var tooling = tank.FromVab && !tank.InstalledTooling.HasValue ? "оснастка неизвестна" :
                    stage.TankTooled ? "размер освоен" : "новая оснастка";
                GUILayout.Label($"{tank.Name} · {tank.Part}", styles.Label);
                GUILayout.Label($"Ø {tank.Diameter:N2} × {tank.Length(stage.PropellantMass):N2} м · {volume:N0} л полн. · " +
                    $"{stage.TankMass:N1} кг сух. · {tooling}", styles.Note);
                if (tank.FromVab) GUILayout.Label("Размер, ёмкости и сухая масса бака взяты из VAB.", styles.Note);
            }
            GUILayout.Space(5);
            GUILayout.BeginHorizontal();
            var burnLimit = stage.Motor.BurnLimit.HasValue ? $"{stage.Motor.BurnLimit:F1} с" : "нет данных";
            StageDetailValue("Горение / TestFlight", $"{stage.Burn:F1} с / {burnLimit}");
            StageDetailValue(leg == null ? "TWR · оценка" : "TWR при включении · PSQP",
                $"{(leg?.IgnitionTwr ?? stage.InitialTwr):F2}");
            StageDetailValue("Isp в вакууме", $"{stage.Motor.VacuumIsp:F1} с");
            GUILayout.EndHorizontal();
            GUILayout.Space(4);
            GUILayout.BeginHorizontal();
            StageDetailValue("Сухая масса", $"{stage.DryMass:N0} кг");
            StageDetailValue("Топливо", $"{stage.PropellantMass:N0} кг");
            StageDetailValue("Масса над ступенью", $"{stage.CarriedMass:N0} кг");
            GUILayout.EndHorizontal();
            if (stage.Motor.PartName != null)
                GUILayout.Label($"{stage.Motor.PartName} · {stage.Motor.Mass:N1} кг сух. на двигатель" +
                    (stage.Motor.FromVab ? " · конфигурация из VAB" : ""), styles.Note);
            Metric("Масса с верхними ступенями", $"{stage.IgnitionMass / 1000:N2} → {(stage.CarriedMass + stage.DryMass) / 1000:N2} т");
            Metric("Доступно в вакууме", $"{stage.AvailableDeltaV(stage.Motor.VacuumIsp):N0} м/с");
            if (leg != null) Metric("Расход по PSQP", $"{leg.Used:N0} м/с");
            if (leg != null && leg.Seconds > stage.Motor.BurnLimit)
                GUILayout.Label($"Горение PSQP {leg.Seconds:F1} с превышает лимит TestFlight.", styles.PadWarning);
            var initialTwr = leg?.IgnitionTwr ?? stage.InitialTwr;
            GUILayout.Label($"Gimbal {stage.Motor.Gimbal:F1}° · боковая тяга / вес до {SizingTrajectory.LateralTwr(initialTwr, stage.Motor.Gimbal):F3}",
                styles.Note);
            if (selectedStage == 1 && initialTwr < .8)
                GUILayout.Label("Вторая ступень с TWR ниже 0,8. Проверь спад скорости при выведении.", styles.PadWarning);
            if (stage.Motor.Gimbal <= 0)
                GUILayout.Label("У двигателя нет отклонения тяги. Для управления нужна отдельная система.", styles.PadWarning);
            GUILayout.EndVertical();
        }

        private static string StageMotor(StageSizing.Stage stage) =>
            stage.Count == 1 ? stage.Motor.Name : $"{stage.Count} × {stage.Motor.Name}";

        private void StageDetailValue(string label, string value)
        {
            GUILayout.BeginVertical(GUILayout.ExpandWidth(true));
            GUILayout.Label(label, styles.Note);
            GUILayout.Label(value, styles.Label);
            GUILayout.EndVertical();
        }
    }
}
