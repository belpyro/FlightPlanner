using MechJebLib.Functions;

namespace FlightPlanner
{
    internal static class OrbitalSpeed
    {
        internal static (double periapsis, double apoapsis) AtApsides(double radius, double mu,
            double periapsisAltitude, double apoapsisAltitude)
        {
            var periapsis = radius + periapsisAltitude;
            var apoapsis = radius + apoapsisAltitude;
            var semiMajor = .5 * periapsis + .5 * apoapsis;
            return (Astro.VmagFromVisViva(mu, semiMajor, periapsis), Astro.VmagFromVisViva(mu, semiMajor, apoapsis));
        }
    }
}
