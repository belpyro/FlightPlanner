using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Reflection;
using UnityEngine;

namespace FlightPlanner
{
    internal static class RealFuelsTanks
    {
        private const BindingFlags Members = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance |
            BindingFlags.Static | BindingFlags.FlattenHierarchy;

        internal sealed class EditorTank
        {
            internal TankSizing.InstalledTank Tank;
            internal double UsableVolume, CalculatedMass;
        }

        internal static TankSizing.Rules Read(out EditorTank[] editorTanks)
        {
            var settings = FindType("RealFuels.MFSSettings");
            if (!(ReadMember(settings, "tankDefinitions") is IDictionary definitions))
                throw new InvalidOperationException("Каталог типов баков RealFuels пока недоступен.");
            var useGross = ReadMember(settings, "basemassUseTotalVolume") is bool gross && gross;
            var multiplier = ReadMember(settings, "useRealisticMass") is bool realistic && realistic
                ? 1 : Number(settings, "tankMassMultiplier", 1);
            var rules = new TankSizing.Rules();
            var management = ReadMember(FindType("RP0.SpaceCenterManagement"), "Instance");
            var complex = ReadMember(ReadMember(management, "ActiveSC"), "ActiveLC");
            if (complex != null && Convert.ToString(ReadMember(complex, "LCType")) == "Pad")
            {
                rules.Pad.Name = ReadMember(complex, "Name") as string;
                rules.Pad.MinMass = Number(complex, "MassMin", 0) * 1000;
                rules.Pad.MaxMass = Number(complex, "MassMax", double.PositiveInfinity) * 1000;
                if (ReadMember(complex, "SizeMax") is Vector3 size)
                {
                    rules.Pad.Diameter = Math.Min(size.x, size.z);
                    rules.Pad.Height = size.y;
                }
                ReadResourceLimits(complex, rules.Pad);
            }

            var tooling = FindType("RP0.ToolingDatabase");
            if (ReadMember(tooling, "toolings") is IDictionary database)
            {
                foreach (DictionaryEntry row in database)
                {
                    if (!(row.Key is string name) || !(row.Value is IEnumerable diameters)) continue;
                    var sizes = new List<TankSizing.Dimensions>();
                    foreach (var entry in diameters.Cast<object>())
                    {
                        var diameter = Number(entry, "Value", 0);
                        if (!(diameter > 0) || !(ReadMember(entry, "Children") is IEnumerable lengths)) continue;
                        foreach (var length in lengths.Cast<object>().Select(item => Number(item, "Value", 0)))
                            if (length > 0) sizes.Add(new TankSizing.Dimensions(diameter, length));
                    }
                    if (sizes.Count > 0) rules.Tooling[name] = sizes.ToArray();
                }
            }

            var sandbox = HighLogic.CurrentGame?.Mode == Game.Modes.SANDBOX;
            var parts = PartLoader.LoadedPartsList.Where(info => info?.partConfig != null && info.category != PartCategories.none &&
                (sandbox || ResearchAndDevelopment.PartTechAvailable(info)));
            var options = new List<TankSizing.Definition>();
            foreach (var info in parts)
            {
                if (info.partPrefab == null) continue;
                var modules = info.partConfig.GetNodes("MODULE");
                var proc = modules.FirstOrDefault(module => module.GetValue("name") == "ProceduralPart");
                var cylinder = modules.FirstOrDefault(module => module.GetValue("name") == "ProceduralShapeCylinder");
                var tank = modules.FirstOrDefault(module => module.GetValue("name") == "ModuleFuelTanks");
                if (proc == null || cylinder == null || tank == null || !Researched(cylinder.GetValue("techRequired"), sandbox)) continue;
                var prefab = info.partPrefab.Modules.Cast<PartModule>().FirstOrDefault(module => module.moduleName == "ModuleFuelTanks");
                foreach (var type in TankTypes(tank, sandbox).Distinct())
                {
                    if (type == null || !definitions.Contains(type)) continue;
                    var definition = definitions[type];
                    var baseMass = tank.GetValue("basemass") ?? ReadMember(definition, "basemass") as string;
                    if (!ParseBaseMass(baseMass, out var baseKg, out var kgPerLitre)) continue;
                    var utilization = Number(definition, "maxUtilization", 0);
                    if (utilization <= 0) utilization = ReadNumber(tank, "maxUtilization", ReadNumber(tank, "utilization", 100));
                    utilization *= .01;
                    var spec = new TankSizing.Definition
                    {
                        Name = type, Part = info.title, Utilization = utilization, BaseKg = baseKg * multiplier,
                        KgPerLitre = kgPerLitre * (useGross ? 1 : utilization) * multiplier,
                        MliKgPerSquareMetre = 1000 * multiplier * Number(definition, "numberOfMLILayers", 0) *
                            Number(prefab, "MLIArealDensity", 0),
                        PressureFed = ReadMember(definition, "highlyPressurized") is bool pressure && pressure,
                        MinDiameter = ReadNumber(proc, "diameterMin", .01), MaxDiameter = ReadNumber(proc, "diameterMax", double.PositiveInfinity),
                        MinLength = ReadNumber(proc, "lengthMin", .01), MaxLength = ReadNumber(proc, "lengthMax", double.PositiveInfinity),
                        MinVolume = 1000 * ReadNumber(proc, "volumeMin", 0),
                        MaxVolume = 1000 * ReadNumber(proc, "volumeMax", double.PositiveInfinity),
                    };
                    if (ReadMember(definition, "tankList") is IDictionary linings)
                    {
                        foreach (DictionaryEntry row in linings)
                        {
                            var fuel = (string)row.Key;
                            if (!Researched(ReadMember(row.Value, "techRequired") as string, sandbox)) continue;
                            var efficiency = Number(row.Value, "utilization", 1);
                            if (efficiency > 0) spec.Fuels[fuel] = (efficiency, 1000 * multiplier * Number(row.Value, "mass", 0));
                        }
                    }
                    if (spec.Fuels.Count > 0) options.Add(spec);
                }
            }
            rules.Definitions = options.ToArray();
            editorTanks = ReadEditorTanks(useGross, multiplier).ToArray();
            rules.Installed = editorTanks.Select(tank => tank.Tank).ToArray();
            rules.PreferredDiameter = rules.Installed.Select(tank => tank.Diameter).DefaultIfEmpty().Max();
            return rules;
        }

        private static void ReadResourceLimits(object complex, TankSizing.Limits pad)
        {
            const int limitRequired = 1;
            const int exemptOnPad = 4;
            var types = ReadMember(ReadMember(FindType("RP0.Database"), "ResourceInfo"), "LCResourceTypes") as IDictionary;
            var handled = ReadMember(complex, "ResourcesHandled") as IDictionary;
            if (types == null || handled == null) return;
            foreach (DictionaryEntry item in types)
            {
                var flags = Convert.ToInt32(item.Value, CultureInfo.InvariantCulture);
                if (!(item.Key is string name) || (flags & limitRequired) == 0 || (flags & exemptOnPad) != 0) continue;
                var density = PartResourceLibrary.Instance.GetDefinition(name)?.density ?? 0;
                if (density <= 0) continue;
                var capacity = handled[name] is IConvertible value ? value.ToDouble(CultureInfo.InvariantCulture) : 0;
                pad.ResourceNames.Add(name);
                pad.ResourceKg.Add(1000 * density * capacity);
            }
        }

        private static IEnumerable<string> TankTypes(ConfigNode tank, bool sandbox)
        {
            yield return tank.GetValue("type");
            foreach (var type in tank.GetValues("typeAvailable")) yield return type;
            var upgradeManager = ReadMember(typeof(PartUpgradeManager), "Handler");
            var isUnlocked = upgradeManager?.GetType().GetMethod("IsUnlocked", new[] { typeof(string) });
            foreach (var upgrade in tank.GetNode("UPGRADES")?.GetNodes("UPGRADE") ?? Array.Empty<ConfigNode>())
                if (sandbox || isUnlocked?.Invoke(upgradeManager, new object[] { upgrade.GetValue("name__") }) is bool unlocked && unlocked)
                    foreach (var type in upgrade.GetValues("typeAvailable")) yield return type;
        }

        private static IEnumerable<EditorTank> ReadEditorTanks(bool useGross, double multiplier)
        {
            var parts = EditorLogic.fetch?.ship?.parts;
            if (parts == null) yield break;
            foreach (var part in parts)
            {
                if (part.FindModulesImplementing<ModuleEngines>().Count > 0) continue;
                var shape = part.Modules.Cast<PartModule>().FirstOrDefault(module => module.moduleName == "ProceduralPart");
                var roTank = part.Modules.Cast<PartModule>().FirstOrDefault(module => module.moduleName == "ModuleROTank");
                var tank = part.Modules.Cast<PartModule>().FirstOrDefault(module => module.moduleName == "ModuleFuelTanks");
                if (tank == null || !(ReadMember(tank, "tanksDict") is IDictionary contents)) continue;
                var name = ReadMember(tank, "type") as string;
                if (string.IsNullOrEmpty(name) || name.StartsWith("Battery", StringComparison.Ordinal)) continue;
                var usable = Number(tank, "volume", 0);
                var gross = Number(tank, "totalVolume", 0);
                if (!(gross > 0)) continue;
                var lining = 0d;
                foreach (var fuel in contents.Values)
                    lining += 1000 * Number(fuel, "Volume", 0) * Number(fuel, "mass", 0);
                var mli = 1000 * Number(tank, "MLIArealDensity", 0) * Number(tank, "totalTankArea", 0) *
                    Number(tank, "totalMLILayers", 0);
                var cylinder = part.Modules.Cast<PartModule>().FirstOrDefault(module => module.moduleName == "ProceduralShapeCylinder");
                var isCylinder = ReadMember(shape, "shapeName") as string == "Cylinder";
                var size = PartGeometryUtil.GetPartRendererBound(part).size;
                var tooling = part.Modules.Cast<PartModule>().FirstOrDefault(module =>
                    module.moduleName == "ModuleToolingPTank" || module.moduleName == "ModuleToolingROTanks");
                var tooled = tooling?.GetType().GetMethod("IsUnlocked", Type.EmptyTypes)?.Invoke(tooling, null) as bool?;
                var moduleMass = 1000 * Number(tank, "mass", 0);
                var dry = DryPartMass(part);
                var installed = new TankSizing.InstalledTank
                {
                    Name = name, Part = part.partInfo.title, GrossVolume = gross, DryMass = dry,
                    Diameter = isCylinder ? Number(cylinder, "diameter", size.x) : Number(roTank, "currentDiameter", Math.Max(size.x, size.z)),
                    Length = isCylinder ? Number(cylinder, "length", size.y) : Number(roTank, "currentLength", size.y),
                    PressureFed = ReadMember(tank, "highlyPressurized") is bool pressure && pressure,
                    Tooled = tooled,
                };
                foreach (PartResource resource in part.Resources)
                    if (resource.flowState && resource.info.density > 0 && resource.maxAmount > 0 && contents.Contains(resource.resourceName))
                        installed.Capacity[resource.resourceName] = resource.maxAmount;
                if (!(installed.Diameter > 0 && installed.Length > 0 && dry > 0) || installed.Capacity.Count == 0) continue;
                yield return new EditorTank
                {
                    Tank = installed, UsableVolume = usable,
                    CalculatedMass = dry - moduleMass + TankSizing.DryMass(1000 * Number(tank, "basemassConst", 0),
                        1000 * Number(tank, "basemassPV", 0), useGross ? gross : usable, lining, mli, multiplier),
                };
            }
        }

        internal static double DryPartMass(Part part) => 1000d *
            (part.mass + part.GetModuleMass(part.mass, ModifierStagingSituation.CURRENT));

        internal static object ReadMember(object value, string name)
        {
            var type = value as Type ?? value?.GetType();
            var target = value is Type ? null : value;
            return type?.GetField(name, Members)?.GetValue(target) ?? type?.GetProperty(name, Members)?.GetValue(target, null);
        }

        private static Type FindType(string name) => AppDomain.CurrentDomain.GetAssemblies()
            .Select(assembly => assembly.GetType(name)).FirstOrDefault(type => type != null);

        internal static double Number(object instance, string name, double fallback) =>
            ReadMember(instance, name) is IConvertible value ? value.ToDouble(CultureInfo.InvariantCulture) : fallback;

        private static double ReadNumber(ConfigNode node, string key, double fallback) =>
            double.TryParse(node?.GetValue(key), NumberStyles.Float, CultureInfo.InvariantCulture, out var number) ? number : fallback;

        private static bool Researched(string tech, bool sandbox) => sandbox || string.IsNullOrEmpty(tech) ||
            ResearchAndDevelopment.GetTechnologyState(tech) == RDTech.State.Available;

        private static bool ParseBaseMass(string expression, out double baseKg, out double kgPerLitre)
        {
            baseKg = kgPerLitre = 0;
            if (string.IsNullOrWhiteSpace(expression)) return false;
            var byVolume = expression.Contains("volume");
            var numeric = expression.Replace("volume", "").Replace("*", "").Trim();
            if (!float.TryParse(numeric, NumberStyles.Float, CultureInfo.InvariantCulture, out var value) || value < 0) return false;
            if (byVolume) kgPerLitre = 1000d * value;
            else baseKg = 1000d * value;
            return true;
        }
    }
}
