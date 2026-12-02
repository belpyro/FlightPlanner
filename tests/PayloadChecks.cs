using System;
using System.Collections.Generic;
using System.Linq;
using FlightPlanner;
using UnityEngine;

internal static class PayloadChecks
{
    private sealed class Item
    {
        internal readonly string Id, Parent;
        internal readonly double DryKg, ResourceKg;
        internal readonly bool Separated;
        internal readonly Bounds? Body;

        internal Item(string id, string parent, double dry, double resource = 0, bool separated = false, Bounds? body = null)
        {
            Id = id;
            Parent = parent;
            DryKg = dry;
            ResourceKg = resource;
            Separated = separated;
            Body = body;
        }
    }

    private static void Main()
    {
        // Topology and masses from the live Veles editor snapshot. The two model envelopes are approximated
        // by saved diameters and attachment extents, so this test checks union math without running Unity.
        var core = new Item("767706280", null, 494.32914564386,
            body: BoundsAt(21.5038319f, .8f, .593877614f));
        var avionics = new Item("3693190544", core.Id, 181.95515871048,
            body: BoundsAt(21.0453968f, 1.20000005f, .32100001f));
        var adapter = new Item("482977315", avionics.Id, 18.5660161077976, separated: true);
        var tank = new Item("2819208019", adapter.Id, 56.9106936454773, 3743.88817716382);
        var engine = new Item("2593602728", tank.Id, 220.09839117527);
        var decoupler = new Item("2666826388", engine.Id, 136.760205030441, separated: true);
        var lowerTank = new Item("4178329674", decoupler.Id, 1292.75548458099, 39839.4054043462);
        var parts = new[]
        {
            core, avionics, adapter, tank, engine,
            new Item("1221247198", adapter.Id, 21.2935004383326, separated: true),
            new Item("2706749703", adapter.Id, 21.2935004383326, separated: true),
            decoupler, lowerTank,
            new Item("1500208091", lowerTank.Id, 1171.19961977005, .70030998904258),
            new Item("3227119046", "1500208091", 750, separated: true),
        };
        var byId = parts.ToDictionary(part => part.Id);
        Func<Item, Item> parent = part => part.Parent == null ? null : byId[part.Parent];
        var excluded = new HashSet<Item>();
        var picked = PayloadSelection.ConnectedTo(avionics, parts, parent, (part, _) => part.Separated, excluded);
        Assert(picked.SequenceEqual(new[] { core, avionics }), "Clicking the avionics must include its parent core and stop at the adapter.");
        var mass = picked.Sum(part => part.DryKg + part.ResourceKg);
        Near(mass, 676.28430435434, 1e-8);
        var size = PayloadSelection.Size(picked.Select(part => part.Body.Value));
        Near(size.x, 1.2, .0001);
        Near(size.y, .9158745, .0001);
        Near(size.z, 1.2, .0001);
        Console.WriteLine($"Veles payload fixture: {picked.Length} parts, {mass:F3} kg, {size.x:F3} × {size.y:F3} × {size.z:F3} m nominal bounds.");

        var withEngine = PayloadSelection.ConnectedTo(engine, parts, parent, (part, _) => part.Separated, excluded);
        Assert(withEngine.SequenceEqual(new[] { adapter, tank, engine }), "Selecting the other side must include the tank and its resources.");
        Near(withEngine.Sum(part => part.DryKg + part.ResourceKg), 4039.463278092365, 1e-8);
        excluded.Add(adapter);
        var manual = PayloadSelection.ConnectedTo(core, parts, parent, (_, __) => false, excluded);
        Assert(manual.SequenceEqual(picked), "A manual cut must stop the entire branch without rerooting the craft.");
        Assert(PayloadSelection.ConnectedTo(adapter, parts, parent, (_, __) => false, excluded).Length == 0,
            "An excluded seed must not produce a payload.");
    }

    private static Bounds BoundsAt(float y, float width, float height) =>
        new Bounds(new Vector3(0, y, 0), new Vector3(width, height, width));

    private static void Near(double actual, double expected, double tolerance) =>
        Assert(Math.Abs(actual - expected) <= tolerance, $"Expected {expected}, got {actual}.");

    private static void Assert(bool condition, string message)
    {
        if (!condition) throw new Exception(message);
    }
}
