using System;
using System.Collections.Generic;
using System.Linq;
using MechJebLib.FuelFlowSimulation;
using MechJebLib.Functions;
using MechJebLib.Primitives;
using MechJebLibBindings;
using MechJebLibBindings.FuelFlowSimulation;

namespace FlightPlanner
{
    internal sealed class Craft : IDisposable
    {
        private readonly SimVesselManager vacuum = new SimVesselManager();
        private readonly SimVesselManager atmosphere = new SimVesselManager();
        internal bool Running => vacuum.FuelFlowSimulation.IsRunning || atmosphere.FuelFlowSimulation.IsRunning;
        internal Site Site { get; private set; }
        internal double Wait { get; private set; }
        internal List<FuelStats> Vacuum => Read(vacuum);
        internal List<FuelStats> Atmosphere => Read(atmosphere);

        private static LaunchSite SelectedLaunchSite()
        {
            var spawn = EditorLogic.fetch?.launchSiteName;
            return string.IsNullOrEmpty(spawn) ? null : PSystemSetup.Instance?.GetLaunchSite(spawn);
        }

        internal static CelestialBody LaunchBody() => SelectedLaunchSite()?.Body ?? FlightGlobals.GetHomeBody();

        internal static Site ReadSite(CelestialBody body, double lat, double lon, double altitude)
        {
            var direction = body.GetSurfaceNVector(lat, lon).WorldToV3Rotated();
            var scaleProbe = body.atmosphereDepth * .15;
            var scaleDensity = body.GetDensity(body.GetPressure(scaleProbe), body.GetTemperature(scaleProbe));
            var scaleHeight = body.atmDensityASL > scaleDensity && scaleDensity > 0
                ? scaleProbe / Math.Log(body.atmDensityASL / scaleDensity) : 8000;

            return new Site
            {
                Radius = body.Radius, Mu = body.gravParameter, AngularSpeed = body.rotates ? 2 * Math.PI / body.rotationPeriod : 0,
                Latitude = Astro.LatitudeFromBCI(direction), Longitude = Astro.LongitudeFromBCI(direction),
                Atmosphere = Math.Max(0, body.atmosphereDepth), Altitude = altitude, Density = body.atmDensityASL,
                ScaleHeight = scaleHeight,
            };
        }

        internal void Start(ShipConstruct ship, Target target)
        {
            var (body, lat, lon, altitude) = LaunchCoordinates();
            Site = ReadSite(body, lat, lon, altitude);
            var pressure = body.GetPressure(altitude);
            var density = body.GetDensity(pressure, body.GetTemperature(altitude));
            if (target.Range >= Math.PI * body.Radius)
                throw new InvalidOperationException("Дальность от точки старта не может превышать половину окружности тела.");
            if (!target.Ballistic && target.Periapsis <= Site.Atmosphere)
                throw new InvalidOperationException("Перигей должен быть выше границы атмосферы.");
            if (!target.Ballistic && target.Apoapsis >= body.sphereOfInfluence - body.Radius)
                throw new InvalidOperationException("Апогей выходит за пределы сферы влияния тела.");
            if (double.IsNaN(target.Inclination)) target.Inclination = Math.Abs(lat);
            var inclination = target.Inclination * Site.Rad;
            if (Math.Abs(inclination) + 1e-4 < Math.Abs(Site.Latitude) ||
                Math.PI - Math.Abs(inclination) + 1e-4 < Math.Abs(Site.Latitude))
                throw new InvalidOperationException("Заданное наклонение недостижимо прямым стартом с этой широты.");
            Wait = AlignToPlane(Site, target);

            PartSet.BuildPartSets(ship.parts, null);
            var velocity = V3.Cross(Site.Rotation, Site.Position);
            foreach (var simulator in new[] { vacuum, atmosphere })
            {
                simulator.Build(ship);
                simulator.SetInitial(0, Site.Position, velocity, Site.Direction);
            }
            vacuum.SetConditions(0, 0, 0, true);
            atmosphere.SetConditions(density, pressure * PhysicsGlobals.KpaToAtmospheres, 0, body.atmosphereContainsOxygen);
            if (!vacuum.TryStartFuelFlowSimulationJob() || !atmosphere.TryStartFuelFlowSimulationJob())
                throw new InvalidOperationException("Не удалось запустить симуляцию расхода топлива MechJeb.");
        }

        internal static double AlignToPlane(Site site, Target target)
        {
            if (!target.Lan.HasValue) return 0;
            if (site.AngularSpeed <= 0) throw new InvalidOperationException("Для этого тела невозможно подобрать время старта по LAN.");
            var wait = Astro.TimeToPlane(2 * Math.PI / site.AngularSpeed, site.Latitude / Site.Rad, site.Longitude / Site.Rad,
                target.Lan.Value, target.Inclination);
            if (double.IsNaN(wait) || double.IsInfinity(wait) || wait < 0)
                throw new InvalidOperationException("MechJeb не нашёл окно для заданного LAN.");
            site.Longitude += wait * site.AngularSpeed;
            return wait;
        }

        private static List<FuelStats> Read(SimVesselManager manager)
        {
            if (manager.FuelFlowSimulation.Exception != null)
                throw new InvalidOperationException(manager.FuelFlowSimulation.Exception.GetBaseException().Message);
            return manager.Segments.Select(stage => stage.DeepCopy()).ToList();
        }

        internal static (CelestialBody body, double latitude, double longitude, double altitude) LaunchCoordinates()
        {
            var launchSite = SelectedLaunchSite();
            var body = launchSite?.Body ?? FlightGlobals.GetHomeBody();
            var center = SpaceCenter.Instance;
            if (body == null || center == null)
                throw new InvalidOperationException("Космодром или параметры планеты пока недоступны.");
            var pad = launchSite?.GetWorldPos();
            var lat = pad == null ? center.Latitude : body.GetLatitude(pad.position);
            var lon = pad == null ? center.Longitude : body.GetLongitude(pad.position);
            return (body, lat, lon, body.TerrainAltitude(lat, lon, true));
        }

        public void Dispose()
        {
            vacuum.Release();
            atmosphere.Release();
        }
    }
}
