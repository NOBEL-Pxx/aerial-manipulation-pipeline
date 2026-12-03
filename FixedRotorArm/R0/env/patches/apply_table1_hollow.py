#!/usr/bin/env python3
"""Apply the R0.4-REV Table I target-excluding hollow branch to am-planner.

This branch does not rely on a standard long corridor polyhedron accidentally
covering the target. After the normal active-SFC generation, it removes every
non-active polyhedron whose interior contains the grasp waypoint target. The
active pre/lat pair is kept, because it carries the body waypoint and the arm
constraint. Any remaining coverage (for example if the target falls inside an
active polyhedron) is removed by a horizontal halfspace just above the target,
which keeps the body waypoint but excludes the target.

The planner, optimizer, task parameters and iteration budget are not changed.
The branch is an independent reconstruction, not the authors' original
Fig. 8(b) implementation.
"""
import pathlib

p = pathlib.Path("/root/am-planner-hollow/src/plan/traj_opt/src/se3_planner.cc")
s = p.read_text()

old = "  vec_E<Ellipsoid3D> pre_ellips, lat_ellips;\n  Vec3f inter_pt;"
new = (
    "  vec_E<Ellipsoid3D> pre_ellips, lat_ellips;\n"
    "  bool table1_delete_target_poly = false;\n"
    '  nh_.param("Table1AblatedDeleteTargetPoly", table1_delete_target_poly, false);\n'
    "  Vec3f inter_pt;"
)
assert old in s
s = s.replace(old, new)

old = """  for (size_t i = 0; i < decompPolys.size(); i++)
  {
    decompPolys[i].add(
        Hyperplane3D(Vec3f(0.0, 0.0, config_.mapHeight), Vec3f(0.0, 0.0, 1.0)));
    decompPolys[i].add(Hyperplane3D(Vec3f(0.0, 0.0, 0.5), Vec3f(0.0, 0.0, -1.0)));
  }
  visualization_->visualizePolyH(decompPolys);
"""

new = """  for (size_t i = 0; i < decompPolys.size(); i++)
  {
    decompPolys[i].add(
        Hyperplane3D(Vec3f(0.0, 0.0, config_.mapHeight), Vec3f(0.0, 0.0, 1.0)));
    decompPolys[i].add(Hyperplane3D(Vec3f(0.0, 0.0, 0.5), Vec3f(0.0, 0.0, -1.0)));
  }

  if (table1_delete_target_poly)
  {
    std::vector<Vec3f> table1_targets;
    for (size_t i = 0; i < inter_info.size(); i++)
    {
      if (inter_info[i].size() >= 8 && inter_info[i](0) == 2.0)
        table1_targets.push_back(Vec3f(inter_info[i](1), inter_info[i](2),
                                       inter_info[i](3)));
    }

    vec_E<Polyhedron3D> kept_polys;
    vec_E<Ellipsoid3D> kept_ellips;
    std::vector<int> old_to_new(decompPolys.size(), -1);
    int deleted = 0;
    for (size_t i = 0; i < decompPolys.size(); i++)
    {
      bool is_active = false;
      for (size_t a = 0; a < inter_polys_ids.size(); a++)
      {
        if (inter_polys_ids[a] == static_cast<int>(i)) is_active = true;
      }

      bool covers_target = false;
      for (size_t t = 0; t < table1_targets.size(); t++)
      {
        if (decompPolys[i].inside(table1_targets[t])) covers_target = true;
      }

      if (!is_active && covers_target)
      {
        deleted++;
        ROS_WARN("[TABLE1_HOLLOW] delete non-active poly %zu because it covers target",
                 i);
        continue;
      }

      old_to_new[i] = static_cast<int>(kept_polys.size());
      kept_polys.push_back(decompPolys[i]);
      kept_ellips.push_back(ellips[i]);
    }

    for (size_t i = 0; i < kept_polys.size(); i++)
    {
      for (size_t t = 0; t < table1_targets.size(); t++)
      {
        if (kept_polys[i].inside(table1_targets[t]))
        {
          kept_polys[i].add(Hyperplane3D(
              Vec3f(0.0, 0.0, table1_targets[t](2) + 0.05),
              Vec3f(0.0, 0.0, -1.0)));
          ROS_WARN("[TABLE1_HOLLOW] clip remaining poly %zu above target z+0.05", i);
        }
      }
    }

    std::vector<int> new_inter_ids;
    for (size_t i = 0; i < inter_polys_ids.size(); i++)
    {
      int old_id = inter_polys_ids[i];
      if (old_id >= 0 && old_id < static_cast<int>(old_to_new.size()) &&
          old_to_new[old_id] >= 0)
        new_inter_ids.push_back(old_to_new[old_id]);
      else
        ROS_ERROR("[TABLE1_HOLLOW] active poly id %d was removed", old_id);
    }

    size_t remaining = 0;
    for (size_t i = 0; i < kept_polys.size(); i++)
      for (size_t t = 0; t < table1_targets.size(); t++)
        if (kept_polys[i].inside(table1_targets[t])) remaining++;

    decompPolys = kept_polys;
    ellips = kept_ellips;
    inter_polys_ids = new_inter_ids;
    ROS_WARN("[TABLE1_HOLLOW] deleted %d non-active target-covering polys; "
             "targets=%zu remaining_target_cover=%zu",
             deleted, table1_targets.size(), remaining);
  }

  visualization_->visualizePolyH(decompPolys);
"""
assert old in s
s = s.replace(old, new)
p.write_text(s)
print("patched", p)
