#!/usr/bin/env python3
"""Apply the R0.4-REV Table I ablated-geometry branch to a copy of am-planner.

The branch keeps every planner/optimizer/task parameter unchanged, and adds one
ROS parameter, Table1AblatedOffset. When > 0, the two active polyhedra generated
at each constrained waypoint are rigidly translated along the local surface
normal by that offset. The pair therefore still intersects, but the intersection
is above the surface and the free space at the waypoint is left hollow, matching
the ablated construction described in the paper's Fig. 8(b) and Sec. VI-B.
"""
import pathlib

p = pathlib.Path("/root/am-planner-ablated/src/plan/traj_opt/src/se3_planner.cc")
s = p.read_text()

s = s.replace(
    "  vec_E<Ellipsoid3D> pre_ellips, lat_ellips;\n  Vec3f inter_pt;",
    "  vec_E<Ellipsoid3D> pre_ellips, lat_ellips;\n"
    "  vec_Vec3f ablated_shifts;\n"
    "  double table1_ablated_offset = 0.0;\n"
    '  nh_.param("Table1AblatedOffset", table1_ablated_offset, 0.0);\n'
    "  Vec3f inter_pt;",
)

old = """      pre_pt = inter_pt + pre_dir * config_.platformR;
      lat_pt = inter_pt + later_dir * config_.platformR;
    }
    else
    {
      pre_pt = previous_pt_avg;
      lat_pt = later_pt_avg;
    }"""
new = """      pre_pt = inter_pt + pre_dir * config_.platformR;
      lat_pt = inter_pt + later_dir * config_.platformR;
      if (table1_ablated_offset > 0.0)
        ablated_shifts.push_back(zd.normalized() * table1_ablated_offset);
      else
        ablated_shifts.push_back(Vec3f::Zero());
    }
    else
    {
      pre_pt = previous_pt_avg;
      lat_pt = later_pt_avg;
      ablated_shifts.push_back(Vec3f::Zero());
    }"""
assert old in s
s = s.replace(old, new)

old = "  reach = false; /* reach the active generated polyhedron */"
new = """  if (table1_ablated_offset > 0.0)
  {
    for (size_t j = 0; j < pre_polys.size() && j < ablated_shifts.size(); j++)
    {
      Polyhedron3D pre_shifted, lat_shifted;
      for (const auto &hp : pre_polys[j].hyperplanes())
        pre_shifted.add(Hyperplane3D(hp.p_ + ablated_shifts[j], hp.n_));
      for (const auto &hp : lat_polys[j].hyperplanes())
        lat_shifted.add(Hyperplane3D(hp.p_ + ablated_shifts[j], hp.n_));
      pre_polys[j] = pre_shifted;
      lat_polys[j] = lat_shifted;
    }
    ROS_WARN("[TABLE1_ABLATED] shifted %zu active polyhedra by %.3f m along surface normal",
             pre_polys.size(), table1_ablated_offset);
  }

  reach = false; /* reach the active generated polyhedron */"""
assert old in s
s = s.replace(old, new)

p.write_text(s)
print("patched", p)
