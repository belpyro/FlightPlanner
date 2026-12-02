using System;
using System.Collections.Generic;
using System.Linq;

namespace FlightPlanner
{
    internal static class SimpleCraft
    {
        internal static SimpleRocket Capture(ShipConstruct ship)
        {
            if (ship == null || ship.parts.Count == 0) throw new InvalidOperationException("Открой ракету в VAB.");
            PartSet.BuildPartSets(ship.parts, null);
            var parts = ship.parts.ToArray();
            var indices = parts.Select((part, i) => new { part, i }).ToDictionary(item => item.part, item => item.i);
            var engines = new List<SimpleRocket.Engine>();
            var separations = new List<SimpleRocket.Separation>();
            var notes = new List<string>();
            var snapshot = new SimpleRocket { Name = ship.shipName, Parts = new SimpleRocket.Part[parts.Length] };
            for (int i = 0; i < parts.Length; i++)
            {
                var part = parts[i];
                snapshot.Parts[i] = new SimpleRocket.Part
                {
                    Parent = part.parent != null && indices.TryGetValue(part.parent, out var parent) ? parent : -1,
                    Stage = part.inverseStage, DryMass = RealFuelsTanks.DryPartMass(part),
                    StagedDryMass = 1000d * (part.mass + part.GetModuleMass(part.mass, ModifierStagingSituation.STAGED)),
                    Clamp = part.FindModuleImplementing<LaunchClamp>() != null,
                    Tanks = part.Resources.Cast<PartResource>().Select(resource => new SimpleRocket.Tank
                    {
                        Resource = resource.info.id, Amount = resource.amount, Density = 1000 * resource.info.density,
                        Enabled = resource.flowState, Priority = part.GetResourcePriority(),
                    }).ToArray(),
                };
                foreach (var decoupler in part.FindModulesImplementing<ModuleDecouplerBase>())
                {
                    if (!decoupler.stagingEnabled || decoupler.isDecoupled || part.inverseStage < 0) continue;
                    var node = part.FindAttachNode(decoupler.explosiveNodeID);
                    var other = node?.attachedPart ?? part.parent;
                    if (other == null || !indices.ContainsKey(other)) continue;
                    var branch = other.parent == part ? indices[other] : i;
                    separations.Add(new SimpleRocket.Separation { Stage = part.inverseStage, Branch = branch });
                    if (decoupler.isOmniDecoupler)
                        foreach (var child in part.children)
                            separations.Add(new SimpleRocket.Separation { Stage = part.inverseStage, Branch = indices[child] });
                }
                if (part.Modules.Cast<PartModule>().Any(module => module.moduleName == "ProceduralFairingDecoupler" && module.stagingEnabled))
                    separations.Add(new SimpleRocket.Separation { Stage = part.inverseStage, Branch = i });
                var modules = part.FindModulesImplementing<ModuleEngines>();
                if (modules.Count == 0) continue;
                var catalog = StageEngineCatalog.ReadPart(part.partInfo, part, true, true).ToArray();
                var mode = part.FindModuleImplementing<MultiModeEngine>();
                foreach (var module in modules)
                {
                    if (!module.isEnabled || part.inverseStage < 0 || !module.stagingEnabled) continue;
                    if (mode != null && module.engineID != (mode.runningPrimary ? mode.primaryEngineID : mode.secondaryEngineID)) continue;
                    if (!StageEngineCatalog.IsRocketMode(module.engineType, module.GetType().Name, module.propellants.Select(prop => prop.name)))
                    {
                        notes.Add("Воздушный двигатель исключён из баллистического профиля.");
                        continue;
                    }
                    var props = module.propellants.Where(prop => prop.ratio > 0).Select(prop =>
                    {
                        var flow = prop.GetFlowMode().ToString();
                        var sources = flow == "NO_FLOW" ? new[] { part } :
                            flow.StartsWith("ALL_VESSEL", StringComparison.Ordinal) || flow.StartsWith("STAGE_PRIORITY", StringComparison.Ordinal)
                                ? parts : part.crossfeedPartSet.GetParts().ToArray();
                        return new SimpleRocket.Propellant
                        {
                            Resource = prop.resourceDef.id, Ratio = prop.ratio, Density = 1000 * prop.resourceDef.density,
                            IgnoreForIsp = prop.ignoreForIsp,
                            UsePriority = flow.Contains("PRIORITY"),
                            Sources = sources.Where(indices.ContainsKey).Select(source => indices[source]).ToArray(),
                        };
                    }).ToArray();
                    if (props.Length == 0) continue;
                    var configured = catalog.FirstOrDefault(engine => engine.EngineId == module.engineID);
                    engines.Add(new SimpleRocket.Engine
                    {
                        Part = i, Stage = part.inverseStage, Name = configured?.Name ?? part.partInfo.title,
                        VacuumThrust = module.maxThrust * 1000 * module.thrustPercentage / 100,
                        MinimumThrottle = module.throttleLocked ? 1 : Math.Max(0, Math.Min(1, module.minThrust / module.maxThrust)),
                        AllowShutdown = module.allowShutdown && !module.throttleLocked,
                        BurnLimit = configured?.BurnLimit ?? double.PositiveInfinity,
                        Isp = CaptureCurve(module.atmosphereCurve),
                        ThrustCurve = module.useThrustCurve ? CaptureCurve(module.thrustCurve) : null,
                        Propellants = props,
                    });
                    if (module.useEngineResponseTime) notes.Add("Запуск двигателей моделируется без задержки раскрутки.");
                }
            }
            snapshot.Engines = engines.Where(engine => engine.VacuumThrust > 0 && engine.Isp.Evaluate(0) > 0).ToArray();
            snapshot.Separations = separations.ToArray();
            snapshot.Notes = notes.Distinct().ToArray();
            if (snapshot.Engines.Length == 0) throw new InvalidOperationException("В сборке нет активируемых ракетных двигателей.");
            return snapshot;
        }

        private static SimpleRocket.Curve CaptureCurve(FloatCurve curve) => new SimpleRocket.Curve
        {
            Keys = curve.Curve.keys.Select(key => new SimpleRocket.Curve.Key
                { X = key.time, Y = key.value, In = key.inTangent, Out = key.outTangent }).ToArray(),
        };

        internal static SimpleAscent.Environment Environment(CelestialBody body, double latitude, double altitude)
        {
            const int steps = 160;
            var atmosphere = Math.Max(0, body.atmosphereDepth);
            var environment = new SimpleAscent.Environment
            {
                Radius = body.Radius, Mu = body.gravParameter, Latitude = latitude * Math.PI / 180,
                LaunchAltitude = altitude, Rotation = body.rotates ? 2 * Math.PI / body.rotationPeriod : 0,
                AtmosphereHeight = atmosphere, SphereOfInfluence = body.sphereOfInfluence,
                Pressure = new double[steps + 1], Density = new double[steps + 1],
            };
            for (int i = 0; i <= steps; i++)
            {
                var height = atmosphere * i / steps;
                var pressure = body.GetPressure(height);
                environment.Pressure[i] = pressure * PhysicsGlobals.KpaToAtmospheres;
                environment.Density[i] = body.GetDensity(pressure, body.GetTemperature(height));
            }
            return environment;
        }
    }
}
