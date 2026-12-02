using System;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;

namespace FlightPlanner
{
    internal static class PayloadSelection
    {
        internal static T[] ConnectedTo<T>(T seed, IReadOnlyCollection<T> parts, Func<T, T> parent,
            Func<T, T, bool> separates, ISet<T> excluded) where T : class
        {
            var neighbours = parts.ToDictionary(part => part, _ => new List<T>());
            foreach (var part in parts)
            {
                var above = parent(part);
                if (above == null || !neighbours.TryGetValue(above, out var joined) ||
                    excluded.Contains(part) || excluded.Contains(above) || separates(part, above)) continue;
                neighbours[part].Add(above);
                joined.Add(part);
            }

            if (!neighbours.ContainsKey(seed) || excluded.Contains(seed)) return Array.Empty<T>();
            var connected = new HashSet<T> { seed };
            var pending = new Queue<T>();
            pending.Enqueue(seed);
            while (pending.Count > 0)
                foreach (var neighbour in neighbours[pending.Dequeue()])
                    if (connected.Add(neighbour)) pending.Enqueue(neighbour);
            return parts.Where(connected.Contains).ToArray();
        }

        internal static bool Separates(Part first, Part second) => SeparatesFrom(first, second) || SeparatesFrom(second, first);

        private static bool SeparatesFrom(Part part, Part neighbour)
        {
            if (part.Modules.Contains("LaunchClamp") || part.Modules.Contains("ProceduralFairingDecoupler")) return true;
            foreach (var module in part.Modules)
            {
                if (!(module is ModuleDecouplerBase decoupler) || !decoupler.isEnabled) continue;
                if (decoupler.isOmniDecoupler) return true;
                if (!string.IsNullOrEmpty(decoupler.explosiveNodeID) &&
                    part.FindAttachNode(decoupler.explosiveNodeID)?.attachedPart == neighbour) return true;
                if (decoupler is ModuleAnchoredDecoupler && part.srfAttachNode?.attachedPart == neighbour) return true;
            }
            return false;
        }

        internal static Vector3 Size(IEnumerable<Bounds> bounds)
        {
            using (var items = bounds.GetEnumerator())
            {
                if (!items.MoveNext()) throw new InvalidOperationException("Не удалось определить габариты выбранных деталей.");
                var total = items.Current;
                while (items.MoveNext()) total.Encapsulate(items.Current);
                return total.size;
            }
        }
    }
}
