using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Web.Script.Serialization;
using CodeWalker.GameFiles;

internal static class FragmentProbe
{
    private static string TypeOf(object value) { return value == null ? null : value.GetType().Name; }

    private static object Inspect(FragPhysicsLOD lod)
    {
        if (lod == null) return null;
        var groups = lod.Groups == null ? new FragPhysTypeGroup[0] : lod.Groups.data_items;
        var children = lod.Children == null ? new FragPhysTypeChild[0] : lod.Children.data_items;
        var body = lod.ArticulatedBodyType;
        var bounds = lod.Bound as BoundComposite;
        var slots = bounds == null || bounds.Children == null ? new Bounds[0] : bounds.Children.data_items;
        return new {
            body = TypeOf(body),
            joints_count = body == null ? (int?)null : body.JointsCount,
            joints = body == null || body.Joints == null ? null :
                body.Joints.data_items.Select((joint, index) => new {
                    index, category = joint == null ? null : joint.Type.ToString(), type = TypeOf(joint)
                }),
            bound_type = TypeOf(lod.Bound),
            bound_slots = slots.Length,
            bound_types = slots.Select(TypeOf).ToArray(),
            same_bound_as_archetype1 = lod.Archetype1 != null && Object.ReferenceEquals(lod.Bound, lod.Archetype1.Bound),
            same_bound_as_archetype2 = lod.Archetype2 != null && Object.ReferenceEquals(lod.Bound, lod.Archetype2.Bound),
            archetype1_type = TypeOf(lod.Archetype1),
            archetype2_type = TypeOf(lod.Archetype2),
            damping = new[] { lod.DampingLinearC, lod.DampingLinearV, lod.DampingLinearV2,
                              lod.DampingAngularC, lod.DampingAngularV, lod.DampingAngularV2 },
            groups = groups.Select((g, index) => new {
                index, parent = g.ParentIndex, first_child = g.ChildIndex, child_count = g.ChildCount,
                group_mass = g.Mass, strength = g.Strength, joint_stiffness = g.JointStiffness,
                force_up = g.ForceTransmissionScaleUp, force_down = g.ForceTransmissionScaleDown,
                rotation_strength = g.RotationStrength, restoring_max_torque = g.RestoringMaxTorque,
                latch_strength = g.LatchStrength, glass_window_index = g.GlassWindowIndex
            }),
            children = children.Select((child, index) => new {
                index, group = child.GroupIndex, tag = child.BoneTag, pristine_mass = child.PristineMass,
                damaged_mass = child.DamagedMass
            })
        };
    }

    private static int Main(string[] args)
    {
        if (args.Length < 2) return 2;
        try
        {
            var reports = new List<object>();
            var registrations = new List<object>();
            foreach (string file in args.Skip(1))
            {
                byte[] data = File.ReadAllBytes(file);
                if (data.Length < 16 || BitConverter.ToUInt32(data, 0) != 0x37435352)
                    throw new InvalidDataException("Expected a standalone RSC7 resource");
                if (Path.GetExtension(file).Equals(".ytyp", StringComparison.OrdinalIgnoreCase))
                {
                    var ytyp = new YtypFile();
                    ytyp.Load(data);
                    registrations.Add(new {
                        dictionary = Path.GetFileNameWithoutExtension(file),
                        archetypes = ytyp.AllArchetypes.Select(archetype => {
                            var def = archetype.BaseArchetypeDef;
                            return new { name_hash = (uint)def.name, asset_hash = (uint)def.assetName,
                                         asset_type = def.assetType.ToString(), lod_distance = def.lodDist };
                        }).ToArray(),
                    });
                    continue;
                }
                var asset = new YftFile();
                asset.Load(data);
                var group = asset.Fragment.PhysicsLODGroup;
                var drawable = asset.Fragment.Drawable;
                reports.Add(new {
                    fixture = Path.GetFileNameWithoutExtension(file),
                    visual = new { high = drawable.DrawableModelsHighPointer != 0,
                                   medium = drawable.DrawableModelsMediumPointer != 0,
                                   high_distance = drawable.LodDistHigh, medium_distance = drawable.LodDistMed },
                    lods = group == null ? new object[0] :
                        new[] { Inspect(group.PhysicsLOD1), Inspect(group.PhysicsLOD2), Inspect(group.PhysicsLOD3) },
                });
            }
            var json = new JavaScriptSerializer();
            File.WriteAllText(args[0], json.Serialize(new { reader = typeof(YftFile).Assembly.FullName, reports, registrations }));
            return 0;
        }
        catch (Exception e)
        {
            Console.Error.WriteLine(e);
            return 1;
        }
    }
}
