using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Reflection;

namespace FlightPlanner
{
    internal static class StageEngineCatalog
    {
        private const BindingFlags Static = BindingFlags.Public | BindingFlags.Static | BindingFlags.FlattenHierarchy;

        internal static List<StageSizing.Engine> Read()
        {
            if (PartLoader.LoadedPartsList == null) throw new InvalidOperationException("Каталог деталей пока недоступен.");
            var sandbox = HighLogic.CurrentGame?.Mode == Game.Modes.SANDBOX;
            var installed = (EditorLogic.fetch?.ship?.parts ?? new List<Part>()).Where(part => part?.partInfo != null)
                .ToLookup(part => part.partInfo.name);
            var result = new List<StageSizing.Engine>();
            foreach (var info in PartLoader.LoadedPartsList)
            {
                if (info?.partPrefab == null || info.category == PartCategories.none) continue;
                try
                {
                    if (!sandbox && !ResearchAndDevelopment.PartTechAvailable(info)) continue;
                    var live = new List<StageSizing.Engine>();
                    foreach (var part in installed[info.name])
                    {
                        try { live.AddRange(ReadPart(info, part, sandbox, fromVab: true)); }
                        catch (Exception ex)
                        {
                            UnityEngine.Debug.LogWarning($"[FlightPlanner] Двигатель VAB {info.name}: {ex.GetBaseException().Message}");
                        }
                    }
                    result.AddRange(live);
                    result.AddRange(ReadPart(info, info.partPrefab, sandbox).Where(engine => !live.Any(current =>
                        current.Configuration == engine.Configuration && current.EngineId == engine.EngineId)));
                }
                catch (Exception ex)
                {
                    UnityEngine.Debug.LogWarning($"[FlightPlanner] Двигатель {info.name}: {ex.GetBaseException().Message}");
                }
            }
            return result.GroupBy(engine => new
            {
                engine.Name, engine.Propellants, engine.Mass, engine.VacuumThrust, engine.SeaThrust, engine.VacuumIsp,
                engine.SeaIsp, engine.BurnLimit, engine.AirStart, engine.PressureFed, engine.Diameter, engine.Length,
                engine.Gimbal, engine.MinimumThrottle,
                engine.FixedPropellant, engine.BurnMultiplier, engine.IgnitionThrustFraction,
            }).Select(group => group.OrderByDescending(engine => engine.FromVab).ThenByDescending(engine => engine.Purchased).First()).ToList();
        }

        internal static IEnumerable<StageSizing.Engine> ReadPart(AvailablePart info, Part part, bool sandbox, bool fromVab = false)
        {
            var engines = part.FindModulesImplementing<ModuleEngines>();
            if (engines.Count == 0) yield break;
            var size = ShipConstruction.CalculateCraftSize(new List<Part> { part }, part);
            var purchased = sandbox || ResearchAndDevelopment.PartModelPurchased(info);
            var mass = fromVab ? RealFuelsTanks.DryPartMass(part) : Math.Max(1000d * info.MinimumMass, RealFuelsTanks.DryPartMass(part));
            var flightCycles = ReadFlightCycles(info);
            var configs = part.Modules.Cast<PartModule>().Where(candidate => IsRealFuelsConfig(candidate.GetType())).ToArray();
            foreach (var module in engines)
            {
                var config = configs.FirstOrDefault(candidate => Targets(candidate, module, engines));
                if (config == null)
                {
                    var name = engines.Count == 1 ? info.title : $"{info.title} · {module.engineID}";
                    var engine = ReadEngine(name, module, null, null, flightCycles, mass, size, true, purchased, null, fromVab);
                    if (engine != null) yield return engine;
                    continue;
                }
                foreach (var engine in ReadConfigurations(info, module, config, sandbox, purchased, mass, size, flightCycles, fromVab))
                    yield return engine;
            }
        }

        private static bool Targets(PartModule config, ModuleEngines module, List<ModuleEngines> engines)
        {
            // RealFuels resolves the module by engineID or moduleIndex, then by its configured module type.
            var type = Value(config, "type") as string;
            if (!string.IsNullOrEmpty(type) && type != module.GetType().Name && type != nameof(ModuleEngines)) return false;
            var id = Value(config, "engineID") as string;
            if (!string.IsNullOrEmpty(id)) return module.engineID == id;
            var index = Value(config, "moduleIndex") as int? ?? -1;
            return (index < 0 ? 0 : index) == engines.IndexOf(module) || engines.Count == 1;
        }

        private static IEnumerable<StageSizing.Engine> ReadConfigurations(AvailablePart info, ModuleEngines module,
            PartModule config, bool sandbox, bool partPurchased, double mass, UnityEngine.Vector3 size, ConfigNode[] flightCycles, bool fromVab)
        {
            var realFuels = config.GetType().Assembly;
            var settings = realFuels.GetType("RealFuels.RFSettings")?.GetProperty("Instance", Static)?.GetValue(null, null);
            var source = Value(config, "configs") as IEnumerable<ConfigNode> ?? Enumerable.Empty<ConfigNode>();
            var rows = ReadRows(config);
            var configurations = rows.Select(row => Value(row, "Node") as ConfigNode).Concat(source)
                .Where(node => node != null).Distinct();
            var selectedNode = rows.Where(row => (Value(row, "IsSelected") as bool?) == true)
                .Select(row => Value(row, "Node") as ConfigNode).FirstOrDefault();
            var selected = Value(config, "configuration") as string;
            var originalMass = Value(config, "origMass") as float? ?? 0;
            var currentMassMultiplier = Value(config, "configMassMult") as float? ?? 1;
            var engineMassMultiplier = Value(settings, "EngineMassMultiplier") as float? ?? 1;
            var scale = Value(config, "scale") as float? ?? 1;
            var limited = Value(settings, "limitedIgnitions") as bool?;
            var techLevel = Value(config, "techLevel") as int? ?? -1;
            var techLevels = techLevel >= 0 ? Value(config, "TechLevels") : null;
            var techMassMultiplier = techLevels?.GetType().GetMethod("MassTL", new[] { typeof(float) })
                ?.Invoke(techLevels, new object[] { 1f }) as float? ?? 1;
            foreach (var cfg in configurations)
            {
                var name = cfg.GetValue("name");
                if (string.IsNullOrEmpty(name)) continue;
                var tech = cfg.GetValue("techRequired");
                if (!sandbox && !string.IsNullOrEmpty(tech) &&
                    ResearchAndDevelopment.GetTechnologyState(tech) != RDTech.State.Available) continue;
                var active = selectedNode != null ? ReferenceEquals(cfg, selectedNode) : name == selected;
                if (fromVab && !active) continue;
                var effectiveMass = active || originalMass <= 0 ? mass :
                    Math.Max(info.MinimumMass * 1000, mass + 1000 * originalMass * engineMassMultiplier * techMassMultiplier *
                        ((Number(cfg, "massMult") ?? 1) * scale - currentMassMultiplier));
                var displayName = rows.Where(row => ReferenceEquals(Value(row, "Node"), cfg))
                    .Select(row => Value(row, "DisplayName") as string).FirstOrDefault();
                var purchased = !partPurchased ? false : sandbox ? true : ConfigPurchased(info.partPrefab, realFuels, cfg);
                var engine = ReadEngine(string.IsNullOrEmpty(displayName) ? name : displayName, module, config, cfg,
                    flightCycles, effectiveMass, size, active, purchased, limited, fromVab, techLevels, techLevel);
                if (engine != null) yield return engine;
            }
        }

        private static object[] ReadRows(PartModule config)
        {
            try
            {
                var rows = config.GetType().GetMethod("BuildConfigRows", Type.EmptyTypes)?.Invoke(config, null) as IEnumerable;
                return rows?.Cast<object>().ToArray() ?? Array.Empty<object>();
            }
            catch (TargetInvocationException) { return Array.Empty<object>(); }
        }

        private static bool? ConfigPurchased(Part part, Assembly realFuels, ConfigNode node)
        {
            try
            {
                var levels = realFuels.GetType("RealFuels.EngineConfigTechLevels");
                var method = levels?.GetMethod("UnlockedConfig", Static, null, new[] { typeof(ConfigNode), typeof(Part) }, null);
                return method?.Invoke(null, new object[] { node, part }) as bool?;
            }
            catch (TargetInvocationException) { return null; }
        }

        private static StageSizing.Engine ReadEngine(string name, ModuleEngines module, PartModule config,
            ConfigNode node, ConfigNode[] flightCycles, double mass, UnityEngine.Vector3 size, bool active, bool? purchased, bool? limited,
            bool fromVab, object techLevels = null, int techLevel = -1)
        {
            var propellants = active ? Array.Empty<ConfigNode>() : node.GetNodes("PROPELLANT");
            var required = active ? module.propellants.Select(prop => prop.name) : propellants.Select(prop => prop.GetValue("name"));
            var engineType = !active && Enum.TryParse(node.GetValue("EngineType"), true, out EngineType configuredType)
                ? configuredType : module.engineType;
            if (!IsRocketMode(engineType, module.GetType().Name, required)) return null;
            if (Flag(node, "atmChangeFlow", module.atmChangeFlow) || Flag(node, "useAtmCurve", module.useAtmCurve) ||
                Flag(node, "useVelCurve", module.useVelCurve) || Flag(node, "useAtmCurveIsp", module.useAtmCurveIsp) ||
                Flag(node, "useVelCurveIsp", module.useVelCurveIsp) || Flag(node, "useThrottleIspCurve", module.useThrottleIspCurve))
                return null;
            var fuels = (active
                ? module.propellants.Where(prop => !prop.ignoreForIsp).Select(prop => prop.name)
                : propellants.Where(prop => !Flag(prop, "ignoreForIsp", false)).Select(prop => prop.GetValue("name")))
                .Where(fuel => !string.IsNullOrEmpty(fuel)).Distinct().ToArray();
            if (fuels.Length == 0) return null;
            var solid = engineType == EngineType.SolidBooster || fuels.Any(IsSolidFuel);
            var grain = solid ? SolidPropellant(module.part.partInfo, fuels) : 0;
            if (solid && !(grain > 0)) return null;

            var curve = module.atmosphereCurve;
            double thrust = module.maxThrust;
            var vacuumMultiplier = 1f;
            var seaMultiplier = 1f;
            float vacIsp, seaIsp;
            if (!active)
            {
                curve = Curve(node.GetNode("atmosphereCurve"));
                thrust = (Number(node, Value(config, "thrustRating") as string ?? "maxThrust") ?? 0) *
                    (Value(config, "scale") as float? ?? 1);
                vacuumMultiplier = config.GetType().GetField("ispVMult", Static)?.GetValue(null) as float? ?? 1;
                seaMultiplier = config.GetType().GetField("ispSLMult", Static)?.GetValue(null) as float? ?? 1;
            }
            if (!active && techLevels != null)
            {
                var levelType = techLevels.GetType();
                if (levelType.GetMethod("ThrustTL", new[] { typeof(float), typeof(ConfigNode) })
                    ?.Invoke(techLevels, new object[] { (float)thrust, node }) is float adjustedThrust) thrust = adjustedThrust;
                var values = new object[] { node, techLevel, 0f, 0f };
                if (!(levelType.GetMethod("TryGetIspAtTL")?.Invoke(techLevels, values) is bool found) || !found) return null;
                vacIsp = (float)values[2];
                seaIsp = Math.Max(0, (float)values[3]);
            }
            else
            {
                if (curve?.Curve == null || curve.Curve.length == 0) return null;
                vacIsp = curve.Evaluate(0) * vacuumMultiplier;
                seaIsp = Math.Max(0, curve.Evaluate(1) * seaMultiplier);
            }
            var testFlight = node?.GetNode("TESTFLIGHT");
            var cycle = flightCycles.FirstOrDefault(candidate => candidate.GetValue("configuration") == (node?.GetValue("name") ?? name)) ??
                (node == null ? flightCycles.FirstOrDefault(candidate => !candidate.HasValue("configuration")) : null);
            var burn = StageSizing.RatedBurnLimit(Number(node, "ratedBurnTime"), Number(node, "ratedContinuousBurnTime"),
                Number(testFlight, "ratedBurnTime"), Number(testFlight, "ratedContinuousBurnTime"),
                Number(cycle, "ratedBurnTime"), Number(cycle, "ratedContinuousBurnTime"),
                active ? AsNumber(Value(module, "ratedBurnTime")) : null,
                active ? AsNumber(Value(module, "ratedContinuousBurnTime")) : null);
            if (!(thrust > 0 && vacIsp > 0 && mass > 0)) return null;

            var ignitions = Number(node, "ignitions");
            var moduleIgnitions = AsNumber(Value(module, "ignitions"));
            var count = active ? moduleIgnitions ?? ignitions : ignitions ?? moduleIgnitions;
            var airStart = limited == false || count == null || count != 0 ||
                !active && ignitions.HasValue && (Value(config, "literalZeroIgnitions") as bool? ?? false) == false;
            var pressureFed = Flag(node, "pressureFed", Value(module, "pressureFed") as bool? ?? false);
            var recipe = active
                ? module.propellants.Select(prop => (name: prop.name, ratio: (double)prop.ratio))
                : propellants.Select(prop => (name: prop.GetValue("name"), ratio: Number(prop, "ratio") ?? 0));
            var mixture = recipe.Where(prop => !string.IsNullOrEmpty(prop.name) && prop.ratio > 0)
                .Select(prop => new TankSizing.Fuel(prop.name, prop.ratio, 1000 * (PartResourceLibrary.Instance.GetDefinition(prop.name)?.density ?? 0)))
                .Where(prop => prop.Density > 0).ToArray();
            var profile = (seconds: 1d, ignition: 1d);
            var thrustCurve = node?.GetNode("thrustCurve");
            if (Flag(node, "useThrustCurve", thrustCurve != null || active && module.useThrustCurve))
                profile = ThrustProfile(Curve(thrustCurve) ?? module.thrustCurve);
            var gimbal = module.part.FindModulesImplementing<ModuleGimbal>().Where(item => !item.gimbalLock)
                .Where(item => item.enablePitch && item.enableYaw)
                .Select(item => Math.Max(0, item.gimbalRange) * Math.Max(0, Math.Min(100, item.gimbalLimiter)) / 100d)
                .DefaultIfEmpty(0).Max();
            if (!active) gimbal = Number(node, "gimbalRange") ?? gimbal;
            var throttle = active ? module.minThrust / module.maxThrust :
                (Number(node, "minThrust") ?? Number(node, "maxThrust") ?? thrust) / (Number(node, "maxThrust") ?? thrust);
            if (fromVab) thrust *= Math.Max(0, Math.Min(100, module.thrustPercentage)) / 100d;
            if (!(thrust > 0)) return null;
            return new StageSizing.Engine(name, string.Join(" + ", fuels), mass, thrust * 1000,
                thrust * 1000 * seaIsp / vacIsp, vacIsp, seaIsp, burn, airStart, pressureFed,
                mixture, Math.Max(size.x, size.z), size.y, purchased, grain, profile.seconds, profile.ignition,
                Math.Max(0, gimbal), double.IsNaN(throttle) ? 1 : Math.Max(0, Math.Min(1, throttle)))
            {
                PartName = module.part.partInfo.title, Configuration = node?.GetValue("name"),
                EngineId = module.engineID, FromVab = fromVab,
            };
        }

        internal static bool IsRocketMode(EngineType engineType, string moduleName, IEnumerable<string> propellants)
        {
            if (engineType == EngineType.Turbine || engineType == EngineType.Piston || engineType == EngineType.ScramJet ||
                moduleName.StartsWith("ModuleEnginesAJE", StringComparison.OrdinalIgnoreCase)) return false;
            // Intake resources can be required for thrust even if they are ignored in the specific impulse calculation.
            return !propellants.Any(propellant => propellant?.StartsWith("Intake", StringComparison.OrdinalIgnoreCase) == true);
        }

        private static bool IsSolidFuel(string fuel) => fuel == "SolidFuel" || fuel == "PBAN" || fuel == "HTPB" || fuel == "PSPC";

        private static double SolidPropellant(AvailablePart info, string[] fuels)
        {
            var tanks = (info.partConfig?.GetNodes("MODULE") ?? Array.Empty<ConfigNode>())
                .Where(node => node.GetValue("name") == "ModuleFuelTanks").SelectMany(node => node.GetNodes("TANK")).ToArray();
            var mass = 0d;
            foreach (var fuel in fuels)
            {
                var definition = PartResourceLibrary.Instance?.GetDefinition(fuel);
                var tank = tanks.FirstOrDefault(node => node.GetValue("name") == fuel);
                var amount = Number(tank, "maxAmount") ?? info.partPrefab.Resources[fuel]?.maxAmount;
                if (definition != null && amount > 0) mass += definition.density * amount.Value * 1000;
            }
            return mass;
        }

        private static FloatCurve Curve(ConfigNode node)
        {
            if (node == null) return null;
            var curve = new FloatCurve();
            curve.Load(node);
            return curve;
        }

        private static (double seconds, double ignition) ThrustProfile(FloatCurve curve)
        {
            if (curve?.Curve == null || curve.Curve.length == 0) return (1, 1);
            // Integrate dm / flow(m) over the normalized grain, avoiding the exact shutdown endpoint.
            const int samples = 256;
            var seconds = 0d;
            for (int i = 0; i < samples; i++)
                seconds += 1 / Math.Max(.001, curve.Evaluate((i + .5f) / samples));
            return (seconds / samples, Math.Max(0, curve.Evaluate(1)));
        }

        private static ConfigNode[] ReadFlightCycles(AvailablePart info) =>
            (info.partConfig?.GetNodes("MODULE") ?? Array.Empty<ConfigNode>())
                .Where(module => module.GetValue("name") == "TestFlightReliability_EngineCycle")
                .SelectMany(module => new[] { module }.Concat(module.GetNodes("CONFIG"))).ToArray();

        private static bool IsRealFuelsConfig(Type type)
        {
            while (type != null)
            {
                if (type.FullName == "RealFuels.ModuleEngineConfigsBase") return true;
                type = type.BaseType;
            }
            return false;
        }

        private static object Value(object target, string name) => target?.GetType().GetField(name)?.GetValue(target) ??
            target?.GetType().GetProperty(name)?.GetValue(target, null);

        private static double? AsNumber(object value) => value is double d ? d : value is float f ? f : value is int i ? (double?)i : null;

        private static double? Number(ConfigNode node, string field) =>
            double.TryParse(node?.GetValue(field), NumberStyles.Float, CultureInfo.InvariantCulture, out var value) &&
            !double.IsInfinity(value) && !double.IsNaN(value) ? (double?)value : null;

        private static bool Flag(ConfigNode node, string field, bool fallback) =>
            bool.TryParse(node?.GetValue(field), out var value) ? value : fallback;
    }
}
