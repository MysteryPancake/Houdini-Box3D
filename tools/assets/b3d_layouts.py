"""Where the nodes go in the Box3D Solver SOP and Box3D Configure (b3d_hda.layout): labelled boxes, flow down the page.

Rows, top to bottom: the inputs; each input prepared (geometry, constraints, collision, ground); the
simulation; each output built from it (simulation points, geometry, proxy, constraints) and the extras
(impacts, guide). Every node the builders create is named in a box, or `layout` prints it as unplaced."""

INPUTS = (0.35, 0.45, 0.65)
PREPARE = (0.4, 0.4, 0.5)
GROUND = (0.4, 0.55, 0.35)
SIMULATION = (0.6, 0.4, 0.3)
OUTPUT = (0.35, 0.5, 0.45)
EXTRA = (0.45, 0.45, 0.45)

SOLVER_LAYOUT = [
    [("Inputs", ["#0", "#1", "#2", "#3", "IN_geometry", "IN_constraints", "IN_proxy", "IN_collision"],
      {"color": INPUTS})],
    [("Geometry", ["world_scale_geometry", "switch_world_scale_geometry", "world_scale_proxy", "switch_world_scale_proxy", "sim_source",
                   "prepare_pieces", "collision_names_pieces", "scale_attributes", "switch_scale_attributes",
                   "emit_flag", "rename_emitted", "switch_emit_pieces", "set_sourcename", "switch_set_sourcename",
                   "create_age", "switch_create_age", "set_active_age_prepare", "set_active_age",
                   "switch_active_age"], {"color": PREPARE}),
     ("Constraints", ["world_scale_constraints", "switch_world_scale_constraints", "scale_constraint_attribs", "switch_scale_constraint_attribs",
                     "rename_emitted_constraints", "switch_emit_constraints",
                     "create_constraint_age", "switch_create_constraint_age", "store_primid"],
      {"color": PREPARE}),
     ("Collision", ["world_scale_collision", "switch_world_scale_collision", "no_collision_packed", "switch_collision_packed", "prepare_collision", "collision_names_collision", "collision_at_start", "collision_rest", "switch_collision_rest",
                    "collision_deforming", "switch_collision_deforming", "collision_unpack", "no_collision_static",
                    "switch_collision_static", "COLLISION_STATIC"], {"color": PREPARE}),
     ("Ground", ["ground_heightfield_in", "ground_heightfield_scale", "switch_ground_scale", "GROUND_HEIGHTFIELD"],
      {"color": GROUND})],
    [("Simulation", ["dopnet"], {"color": SIMULATION})],
    [("Simulation Points", ["import_points", "fold_pscale", "switch_fold_pscale", "points_only", "sim_points", "rename_copies", "drop_sourcename", "switch_rename_copies", "replica_attribs",
                            "replica_points", "unscale_points",
                            "switch_unscale_points", "add_scale", "switch_add_scale", "OUT_points"], {"color": OUTPUT}),
     ("Geometry Output", ["at_start_emit_flags", "names_emit_flags", "order_points_current_emit_flags", "pick_current_emit_flags", "order_points_start_emit_flags", "pick_start_emit_flags", "merge_deforming_emit_flags", "sort_deforming_emit_flags", "delete_order_emit_flags", "switch_deforming_emit_flags", "at_start_geometry", "order_points_current_geometry", "pick_current_geometry", "order_points_start_geometry", "pick_start_geometry", "merge_deforming_geometry", "sort_deforming_geometry", "delete_order_geometry", "switch_deforming_geometry", "names_geometry", "names_now_geometry", "emit_flag_geometry", "emit_now_geometry", "emit_keep_geometry", "rename_emit_geometry", "emit_attrib_geometry", "EMIT_GEOMETRY", "emit_rest_geometry", "import_emitted_geometry", "merge_emitted_geometry", "emit_clean_geometry", "switch_emit_geometry", "fill_point_names_geometry", "fill_prim_names_geometry", "switch_fill_names_geometry", "replicate_geometry", "rename_replicas_geometry", "merge_replicas_geometry", "replica_clean_geometry", "switch_replicate_geometry", "simulated_render", "remove_deleted_geometry", "hold_sim_points", "switch_hold_sim_points", "refused_sim_points", "switch_refused_sim_points", "unfold_pscale_drawn", "switch_unfold_pscale_drawn", "transform_geometry", "move_pieces_points", "hold_move_points", "switch_hold_move_points", "refused_move_points", "switch_refused_move_points", "move_pieces_geometry", "promote_name_geometry", "switch_promote_name_geometry", "unscale_geometry", "switch_unscale_geometry",
                          "switchif_beforestart", "OUT_geometry"], {"color": OUTPUT}),
     ("Proxy Output", ["at_start_proxy", "order_points_current_proxy", "pick_current_proxy", "order_points_start_proxy", "pick_start_proxy", "merge_deforming_proxy", "sort_deforming_proxy", "delete_order_proxy", "switch_deforming_proxy", "names_proxy", "names_now_proxy", "emit_flag_proxy", "emit_now_proxy", "emit_keep_proxy", "rename_emit_proxy", "emit_attrib_proxy", "EMIT_PROXY", "emit_rest_proxy", "import_emitted_proxy", "merge_emitted_proxy", "emit_clean_proxy", "switch_emit_proxy", "fill_point_names_proxy", "fill_prim_names_proxy", "switch_fill_names_proxy", "replicate_proxy", "rename_replicas_proxy", "merge_replicas_proxy", "replica_clean_proxy", "switch_replicate_proxy", "remove_deleted_proxy", "transform_proxy", "promote_name_proxy", "switch_promote_name_proxy", "unscale_proxy", "switch_unscale_proxy",
                       "switchif_beforestart_proxy", "no_proxy", "switch_proxy_connected", "OUT_proxy"],
      {"color": OUTPUT}),
     ("Constraints Output", ["import_constraints", "blast_broken", "switchif_keepbroken", "unfold_pscale_constraints", "switch_unfold_pscale_constraints", "transform_constraints",
                             "reset_world_anchors", "move_pieces_constraints", "import_collision_points",
                             "collision_points_only",                             "drop_piece_names", "fold_pscale_collision", "switch_fold_pscale_collision",
                             "transform_collision_anchors", "move_pieces_collision_anchors",
                             "switch_collision_anchors", "move_deforming_anchors", "switch_deforming_anchors",
                             "unscale_constraint_attribs",
                             "switch_unscale_constraint_attribs", "distance_beyond_rest", "unscale_constraints",
                             "switch_unscale_constraints",
                             "delete_internal_constraint_attribs", "constraints_result",
                             "switchif_beforestart_constraints", "OUT_constraints"],
      {"color": OUTPUT})],
    [("Impacts", ["import_impacts", "unscale_impacts", "switch_unscale_impacts", "IMPACTS"], {"color": EXTRA}),
     ("Guide", ["import_shapes", "tint_shapes", "unscale_shapes", "switch_unscale_shapes", "no_shapes", "switch_show_shapes",
                "switchif_beforestart_shapes", "import_collision_shapes", "tint_collision_shapes",
                "unscale_collision_shapes", "switch_unscale_collision_shapes", "switch_show_collision_shapes", "switchif_beforestart_collision_shapes",
                "constraint_guide_radius", "false_color_value", "false_color_top", "false_color_constraints", "false_color_drop", "switch_false_color", "constraint_guide_wire", "switch_thick_constraints", "switch_show_constraints", "switchif_beforestart_constraint_guide", "color_impacts",
                "switch_show_impacts", "switchif_beforestart_impact_guide", "import_contacts", "unscale_contacts",
                "switch_unscale_contacts", "unscale_contact_values", "switch_unscale_contact_values", "draw_contacts",
                "switch_show_contacts", "switchif_beforestart_contacts", "import_collision_geo", "dim_collision_geo", "unscale_collision_geo", "switch_unscale_collision_geo",
                "switch_show_collision_geo", "switchif_beforestart_collision_geo", "ground_box", "pose_ground_box",
                "ground_box_edges", "switch_ground_style", "import_ground_plane", "ground_plane_lines",
                "switch_ground_plane_style", "unscale_ground_plane", "switch_unscale_ground_plane", "merge_ground_box", "import_ground_field",
                "unscale_ground_field", "switch_unscale_ground_field", "switch_ground_guide",
                "switchif_beforestart_ground", "merge_guide", "guide_wireframe", "GUIDE_GEO"], {"color": EXTRA})],
]

# The DOP network inside it. The relationships are a grid: fifteen nodes, each wired only to its Enable Switch.
RELATIONSHIP_NAMES = ["weld", "spherical", "revolute", "prismatic", "distance", "motor", "parallel", "wheel",
                      "filter", "motionlock", "glue", "hard", "spring", "soft", "conetwist"]
DOP_LAYOUT = [
    [("Objects", ["pieces", "emitted_geometry", "emitted_proxy", "use_emission", "collision", "collision_static", "collision_static_data", "collision_source"],
      {"color": PREPARE}),
     ("Relationships", RELATIONSHIP_NAMES, {"grid": 5, "color": EXTRA})],
    [("Constraints", ["no_relationship"] + [f"switch_use_{n}" for n in RELATIONSHIP_NAMES]
                     + ["relationships", "constraint_geometry", "use_constraints", "pieces_and_collision",
                        "use_collision"], {"color": PREPARE}),
     ("Ground", ["ground_none", "groundplane", "ground_heightfield", "switch_ground", "ground_data"],
      {"color": GROUND}),
     ("Forces", ["FORCES"], {"color": EXTRA})],
    # Emit RBDs: four SOP Solvers, each behind an Enable Solver for before and for after the step.
    [("Emission", ["emit_pieces", "emit_constraints", "emit_geometry", "emit_proxy"]
                  + [f"enable_emit_{n}_{w}" for w in ("before", "after")
                     for n in ("pieces", "constraints", "geometry", "proxy")]
                  + ["emission_before", "emission_after"], {"color": PREPARE}),
     ("Solve", ["objects_and_ground", "box3d_solver", "add_active_age", "enable_active_age", "constraint_updates", "enable_constraint_updates", "multisolver",
                 "output"], {"color": SIMULATION})],
]

# Box3D Configure.
CONFIGURE_LAYOUT = [
    [("Inputs", ["#0", "#1", "#2", "#3", "IN_geometry", "IN_constraints", "IN_proxy", "IN_bounds"],
      {"color": INPUTS})],
    [("Pack", ["pack_geometry", "pack_proxy", "target"], {"color": PREPARE}),
     ("Bounds", ["bounds_box", "use_bounds_geometry", "bounds_object", "bounds_volume", "bounding_type",
                 "any_bounds"], {"color": GROUND})],
    [("Attributes", ["set_attributes", "pin_marker", "pin_any", "switch_pins", "add_pin_constraints", "strip_pin_marker", "strip_bounds_group"],
      {"color": SIMULATION})],
    [("Visualize", ["vis_value", "vis_min", "vis_max", "vis_color", "explode_pieces", "use_explode",
                    "OUT_visualize", "hist_grid", "hist_color", "hist_xform", "HISTOGRAM",
                    "DISPLAY"], {"color": GROUND})],
    [("Outputs", ["geometry_result", "proxy_result", "OUT_geometry", "OUT_constraints", "OUT_proxy"],
      {"color": OUTPUT})],
]

# Box3D Constraint Properties.
CONSTRAINT_PROPERTIES_LAYOUT = [
    [("Inputs", ["#0", "#1", "#2", "IN_geometry", "IN_constraints", "IN_proxy"], {"color": INPUTS})],
    [("Select", ["index_lines", "warn_if_no_constraints", "group_constraints", "pick_constraints"],
      {"color": PREPARE})],
    [("Attributes", ["create_settings", "set_properties", "run_vexpressions", "switch_vexpressions", "stash", "edit_point_attribs", "edit_line_attribs", "apply_edits", "switch_edits", "strip_group",
                     "strip_index"],
      {"color": SIMULATION})],
    [("Viewer", ["edit_lines", "selected_lines", "CONSTRAINT", "get_xform", "HANDLE", "guide_size", "guide_pscale", "guide_axis_x", "guide_color_x", "guide_axis_y", "guide_color_y", "guide_axis_z", "guide_color_z", "guide_frame", "guide_frames", "no_guides", "switch_guides", "GUIDES",
                 "glow_lines", "GLOW", "number_points", "widgets"], {"color": GROUND})],
    [("Outputs", ["OUT_geometry", "OUT_constraints", "OUT_proxy"], {"color": OUTPUT})],
]
