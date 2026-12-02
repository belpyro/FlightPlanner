using System;
using System.Linq;
using System.Threading;
using UnityEngine;

namespace FlightPlanner
{
    public sealed partial class EditorWindow
    {
        private string simpleDragArea = "0", simpleLastStage = "";
        private bool simpleConditions, simpleControlDetails, simpleIdeal;
        private Result simpleIdealResult;
        private SimpleOptimizer.Solution simpleIdealSource;

        private static Result CalculateSimple(SimpleAscent.Environment environment, SimpleRocket rocket, Target target,
            CancellationToken token)
        {
            var solution = SimpleOptimizer.Calculate(environment, rocket, target.Range, target.Azimuth,
                target.MinimumAltitude, target.DragArea, target.LastStage, token);
            var prediction = solution.Profile;
            var result = new Result
            {
                Target = target, Simple = solution, Ballistic = solution.Ideal, Required = prediction.DeltaV,
                Range = prediction.Range, PeakAltitude = prediction.PeakAltitude, Apoapsis = prediction.PeakAltitude,
                Seconds = prediction.Seconds, Reached = prediction.Reached,
                Cutoff = prediction.CutoffAltitude, CutoffSpeed = prediction.CutoffSpeed,
                Inclination = Math.Abs(prediction.Settings.Inclination),
            };
            result.Samples.AddRange(prediction.Points.Select(point => new Sample
                { Time = point.Time, Range = point.Range, Altitude = point.Altitude }));
            return result;
        }

        private static string SimpleStatus(SimpleOptimizer.Solution solution)
        {
            if (solution.Profile.Reached) return "Simple-профиль проверен до нисходящего пересечения 100 км.";
            return solution.Profile.Failure ?? "Показан ближайший найденный профиль. Цель пока не достигнута.";
        }

        private void DrawSimpleAscent()
        {
            BeginPanels();
            Pair("Downrange, км", ref range, "Мин. апогей, км", ref minimum);
            Field("Азимут цели по поверхности, °", ref ballisticAzimuth);
            Metric("Вход при снижении", "100 км");
            Rule();
            GUILayout.Label("Ракета для Simple-профиля", styles.Heading);
            GUILayout.Space(7);
            GUILayout.Label(EditorLogic.fetch?.ship?.shipName ?? "Текущая сборка VAB", styles.Label);
            GUILayout.Label("Двигатели, ступени, заправка и массы", styles.Note);
            GUILayout.Space(8);
            simpleConditions = Disclosure(simpleConditions, "Условия подъёма");
            if (simpleConditions)
            {
                Field("Площадь сопротивления CdA, м²", ref simpleDragArea);
                Field("Последняя ступень (опц.)", ref simpleLastStage);
            }
            GUILayout.Space(12);
            if (GUILayout.Button("Подобрать Simple-профиль", styles.Primary)) captureRequested = true;
            GUILayout.Space(7);
            GUILayout.Label("Минимальная Δv при достижении заданного downrange и апогея.", styles.Note);
            GUI.enabled = true;
            if (compute != null && GUILayout.Button("Отменить", styles.Button)) cancellation.Cancel();

            NextPanel("Результат");
            GUILayout.BeginHorizontal();
            if (GUILayout.Button("MechJeb Simple", simpleIdeal ? styles.Tab : styles.Selected)) simpleIdeal = false;
            if (GUILayout.Button("Идеальная баллистика", simpleIdeal ? styles.Selected : styles.Tab)) simpleIdeal = true;
            GUILayout.EndHorizontal();
            GUILayout.Space(12);
            var solution = result?.Simple;
            var stale = dirty || (solution != null && solvedLaunchSite != EditorLogic.fetch?.launchSiteName);
            if (stale && solution != null) GUILayout.Label("Сборка или параметры изменены. Показан предыдущий расчёт.", styles.Note);
            if (!string.IsNullOrEmpty(status)) GUILayout.Label(status, styles.Note);
            GUILayout.Space(7);
            if (simpleIdeal) DrawSimpleIdeal(solution);
            else DrawSimpleSettings(solution, stale);
            EndPanels();
        }

        private void SimpleSetting(string english, string russian, string value)
        {
            GUILayout.BeginHorizontal();
            GUILayout.BeginVertical();
            GUILayout.Label(english, styles.Label);
            GUILayout.Label(russian, styles.Note);
            GUILayout.EndVertical();
            GUILayout.Space(10);
            GUILayout.Label(value, styles.Value, GUILayout.ExpandWidth(false));
            GUILayout.EndHorizontal();
            GUILayout.Space(5);
        }

        private void DrawSimpleSettings(SimpleOptimizer.Solution solution, bool stale)
        {
            GUILayout.Label("Параметры для ручного ввода", styles.Heading);
            GUILayout.Space(8);
            var settings = solution?.Profile.Settings;
            SimpleSetting("Ascent profile", "Режим наведения", "Classic");
            SimpleSetting("Orbit altitude", "Целевой апогей", settings == null ? "— км" : $"{settings.Apoapsis / 1000:F3} км");
            SimpleSetting("Orbit inc.", "Наклонение", settings == null ? "— °" : $"{settings.Inclination:F3}°");
            SimpleSetting("Automatic Altitude Turn", "Автоматический профиль", "Выкл.");
            SimpleSetting("Turn start altitude", "Высота начала поворота", settings == null ? "— км" : $"{settings.StartAltitude / 1000:F3} км");
            SimpleSetting("Turn start velocity", "Скорость начала поворота", settings == null ? "— м/с" : $"{settings.StartVelocity:F1} м/с");
            SimpleSetting("Turn end altitude", "Высота окончания поворота", settings == null ? "— км" : $"{settings.EndAltitude / 1000:F3} км");
            SimpleSetting("Final flight path angle", "Конечный угол траектории", settings == null ? "— °" : $"{settings.FinalAngle:F3}°");
            SimpleSetting("Turn shape", "Форма поворота", settings == null ? "— %" : $"{settings.Shape * 100:F3}%");
            SimpleSetting("Skip Circularization", "Пропустить циркуляризацию", "Вкл.");
            simpleControlDetails = Disclosure(simpleControlDetails, "Ограничения и управление MechJeb");
            if (simpleControlDetails)
            {
                Metric("Limit AoA", "Выкл.");
                Metric("Corrective steering", "Выкл.");
                Metric("Autostage", "Вкл.");
                Metric("Autostage stop at stage", settings == null ? "—" : settings.StopStage.ToString());
                Metric("Pre / post stage delay", "0 / 0 с");
                Metric("Limit acceleration / throttle", "Выкл.");
                Metric("Force roll", "Выкл.");
                if (settings != null && settings.Inclination < 0)
                    GUILayout.Label("Отрицательное наклонение выбирает южную ветвь старта.", styles.Note);
            }
            GUILayout.Space(9);
            var enabled = GUI.enabled;
            GUI.enabled = solution != null && !stale && !Busy;
            if (GUILayout.Button("Скопировать параметры", styles.Button, GUILayout.ExpandWidth(false)))
                GUIUtility.systemCopyBuffer = settings.ClipboardText() +
                    (solution.Profile.Reached ? "" : "\nUnconfirmed profile — target constraints were not met.");
            GUI.enabled = enabled;
            Rule();
            GUILayout.Label("Проверка Simple-профиля", styles.Heading);
            var profile = solution?.Profile;
            Metric("Downrange на 100 км", profile == null ? "— км" : $"{profile.Range / 1000:F2} км");
            Metric("Отклонение дальности", profile == null ? "— км" : $"{(profile.Range - result.Target.Range) / 1000:+0.00;-0.00;0} км");
            Metric("Промах по точке цели", profile == null ? "— км" : $"{profile.Miss / 1000:F2} км");
            Metric("Допуск", profile == null ? "— км" : $"±{profile.Tolerance / 1000:F2} км");
            Metric("Расход Δv с потерями", profile == null ? "— м/с" : $"{profile.DeltaV:F0} м/с");
            if (profile == null) return;
            Metric("Апогей", $"{profile.PeakAltitude / 1000:F1} км");
            Metric("Время до входа", Duration(profile.Seconds));
            Metric("Сходимость по шагу", $"{solution.IntegrationDifference:F0} м");
            GUILayout.Space(7);
            DrawChart(result);
            GUILayout.Label("Модель предполагает точное наведение. Сопротивление задаётся CdA, вращение и изменение массы учитываются в полёте.", styles.Note);
            foreach (var note in solution.Notes) GUILayout.Label(note, styles.Note);
        }

        private void DrawSimpleIdeal(SimpleOptimizer.Solution solution)
        {
            GUILayout.Label("Идеальный бросок", styles.Heading);
            if (solution == null) { DrawChart(null); return; }
            if (simpleIdealSource != solution)
            {
                simpleIdealSource = solution;
                simpleIdealResult = new Result { Target = result.Target, Range = solution.Ideal.Range };
                simpleIdealResult.Samples.AddRange(solution.Ideal.Points.Select(point => new Sample
                    { Time = point.Time, Altitude = point.Altitude, Range = point.Range }));
            }
            DrawChart(simpleIdealResult);
            Metric("Дальность до входа", $"{solution.Ideal.Range / 1000:F1} км");
            Metric("Минимальная идеальная Δv", $"{solution.Ideal.DeltaV:F0} м/с");
            Metric("Апогей", $"{solution.Ideal.Apogee / 1000:F1} км");
            Metric("Угол мгновенного броска", $"{solution.Ideal.LaunchAngle:F2}°");
            Metric("Азимут мгновенного броска", $"{solution.Ideal.LaunchAzimuth:F2}°");
            Metric("Время до входа", Duration(solution.Ideal.Seconds));
            GUILayout.Label("Импульсная оценка. Профиль реального подъёма подбирается по сборке VAB.", styles.Note);
        }
    }
}
