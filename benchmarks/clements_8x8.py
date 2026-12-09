"""LiDAR Clements 8x8 benchmark converted to a gdsfactory schematic.

The instance placements and logical nets come from LiDAR's clements_8x8.yml.
`SOURCE_YAML` and `REFERENCE_GDS` (LiDAR's routed layout, for comparisons)
are paths inside a checkout of the LiDAR repository. A copy of the first
is `tests/data/lidar/clements_8x8.yml`, which the alignment test reads.
"""

from __future__ import annotations

import gdsfactory as gf
from gdsfactory.gpdk import get_generic_pdk
from gdsfactory.schematic import Instance, Net, Placement, Schematic

SOURCE_YAML = "src/picroute/benchmarks/clements_8x8/clements_8x8.yml"
REFERENCE_GDS = "src/picroute/result/LiDAR/main_results/clements_8x8_comp_LiDAR_id-2.gds"
DIE_AREA_UM = ((0.0, 0.0), (4800.0, 1600.0))

GC_SETTINGS = {
    "parameters": (
        -2.4298362615732447,
        0.1,
        0.48007023217536954,
        0.1,
        0.607397685752365,
        0.1,
        0.4498844003086115,
        0.1,
        0.4274116312627637,
        0.1,
        0.4757904248387285,
        0.1,
        0.5026649898504233,
        0.10002922416240886,
        0.5100366774007897,
        0.1,
        0.494399635363353,
        0.1079599958465788,
        0.47400592737426483,
        0.14972685326277918,
        0.43272750134545823,
        0.1839530796530385,
        0.3872023336708212,
        0.2360175325711591,
        0.36032212454768675,
        0.24261846353500535,
        0.35770350120764394,
        0.2606637836858316,
        0.3526104381544335,
        0.24668202254540886,
        0.3717488388788273,
        0.22920754299702897,
        0.37769616507688464,
        0.2246528336925301,
        0.3765437598650894,
        0.22041773376471022,
        0.38047596041838994,
        0.21923601658169187,
        0.3798873698864591,
        0.21700438236445285,
        0.38291698672245644,
        0.21827768053295463,
        0.3641322152037017,
        0.23729077006065105,
        0.3676834419346081,
        0.24865079519725933,
        0.34415050295044936,
        0.2733570818755685,
        0.3306230780901629,
        0.27350446437732157,
    ),
    "layer_slab": "SLAB150",
    "taper_angle": 55,
    "taper_length": 12.6,
    "fiber_angle": 5,
    "info": None,
    "bias_gap": 0,
    "cross_section": "strip",
}

MMI1X2_SETTINGS = {
    "width": None,
    "width_taper": 1.0,
    "length_taper": 10.0,
    "length_mmi": 5.5,
    "width_mmi": 2.5,
    "gap_mmi": 0.25,
    "taper": "taper",
    "straight": "straight",
    "cross_section": "strip",
}

MOD_MZI1X2_SETTINGS = {
    "delta_length": 10.0,
    "length_y": 2.0,
    "length_x": 0.1,
    "bend": "bend_euler",
    "straight": "straight",
    "straight_y": None,
    "straight_x_top": None,
    "straight_x_bot": None,
    "splitter": "mmi1x2",
    "combiner": "mmi1x2",
    "with_splitter": True,
    "port_e1_splitter": "o2",
    "port_e0_splitter": "o3",
    "port_e1_combiner": "o2",
    "port_e0_combiner": "o3",
    "port1": "o1",
    "port2": "o2",
    "nbends": 2,
    "cross_section": "strip",
    "cross_section_x_top": None,
    "cross_section_x_bot": None,
    "mirror_bot": False,
    "add_optical_ports_arms": False,
    "min_length": 0.01,
    "auto_rename_ports": True,
}

MZI_ARRAY_SETTINGS = {
    "delta_length": 10.0,
    "length_y": 2.0,
    "length_x": 200,
    "bend": "bend_euler",
    "straight": "straight",
    "straight_y": None,
    "straight_x_top": "straight_heater_metal",
    "straight_x_bot": None,
    "splitter": "mmi2x2",
    "combiner": "mmi2x2",
    "with_splitter": True,
    "port_e1_splitter": "o3",
    "port_e0_splitter": "o4",
    "port_e1_combiner": "o3",
    "port_e0_combiner": "o4",
    "port1": "o1",
    "port2": "o2",
    "nbends": 2,
    "cross_section": "strip",
    "cross_section_x_top": None,
    "cross_section_x_bot": None,
    "mirror_bot": False,
    "add_optical_ports_arms": False,
    "min_length": 0.01,
    "auto_rename_ports": True,
}

EMPTY_SETTINGS = {}

SETTINGS_BY_GROUP = {
    "gc": GC_SETTINGS,
    "mmi1x2": MMI1X2_SETTINGS,
    "mod_mzi1x2": MOD_MZI1X2_SETTINGS,
    "mzi_array": MZI_ARRAY_SETTINGS,
    "lidar_empty": EMPTY_SETTINGS,
}

LIDAR_LAYER = (1, 0)

GC_PINS = {
    "o1": (0.0, 12.873000000000001, 0.5, 180.0),
}
MMI1X2_PINS = {
    "o1": (0.0, 1.25, 0.5, 180.0),
    "o2": (25.5, 1.875, 0.5, 0.0),
    "o3": (25.5, 0.625, 0.5, 0.0),
}
MOD_MZI1X2_PINS = {
    "o1": (0.0, 27.875, 0.5, 180.0),
    "o2": (91.10000000000001, 27.875, 0.5, 0.0),
}
MZI_ARRAY_PINS = {
    "o1": (0.0, 27.25, 0.5, 180.0),
    "o2": (0.0, 28.5, 0.5, 180.0),
    "o4": (291.0, 27.25, 0.5, 0.0),
    "o3": (291.0, 28.5, 0.5, 0.0),
}


def _lidar_macro_component(
    *,
    component: str,
    settings: dict[str, object],
    pins: dict[str, tuple[float, float, float, float]],
) -> gf.Component:
    base = gf.get_component(component, settings=settings)
    c = gf.Component()
    ref = c.add_ref(base)
    bbox = ref.dbbox()
    ref.dmove((-float(bbox.left), -float(bbox.bottom)))
    for name, (x, y, width, orientation) in pins.items():
        c.add_port(
            name=name,
            center=(x, y),
            width=width,
            orientation=orientation,
            layer=LIDAR_LAYER,
        )
    return c


def clements_lidar_gc() -> gf.Component:
    """Grating coupler macro of the LiDAR Clements benchmark.

    The `grating_coupler_elliptical_lumerical` cell with `GC_SETTINGS`, moved
    so its bounding box starts at (0, 0), carrying only the port of `GC_PINS`:
    `o1` on the left edge, facing 180 degrees. Builds a new component on
    every call and needs the generic PDK to be active.
    """
    return _lidar_macro_component(
        component="grating_coupler_elliptical_lumerical",
        settings=GC_SETTINGS,
        pins=GC_PINS,
    )


def clements_lidar_mmi1x2() -> gf.Component:
    """1x2 MMI macro of the fan-out tree of the LiDAR Clements benchmark.

    The `mmi1x2` cell with `MMI1X2_SETTINGS`, moved so its bounding box
    starts at (0, 0), carrying only the ports of `MMI1X2_PINS`: the input
    `o1` facing 180 degrees and the outputs `o2` (upper) and `o3` (lower)
    facing 0 degrees, 25.5 um to the right. Builds a new component on every
    call and needs the generic PDK to be active.
    """
    return _lidar_macro_component(
        component="mmi1x2",
        settings=MMI1X2_SETTINGS,
        pins=MMI1X2_PINS,
    )


def clements_lidar_mod_mzi1x2() -> gf.Component:
    """Two-port MZI macro (`mod_mzi1x2_*`) of the LiDAR Clements benchmark.

    The `mzi` cell with `MOD_MZI1X2_SETTINGS` (1x2 MMIs as splitter and
    combiner), moved so its bounding box starts at (0, 0), carrying only the
    ports of `MOD_MZI1X2_PINS`: the input `o1` facing 180 degrees and the
    output `o2` facing 0 degrees, 91.1 um to the right. Builds a new
    component on every call and needs the generic PDK to be active.
    """
    return _lidar_macro_component(
        component="mzi",
        settings=MOD_MZI1X2_SETTINGS,
        pins=MOD_MZI1X2_PINS,
    )


def clements_lidar_mzi_array() -> gf.Component:
    """2x2 MZI macro (`mzi_array_*`) of the LiDAR Clements benchmark.

    The `mzi` cell with `MZI_ARRAY_SETTINGS` (2x2 MMIs, a metal heater in the
    top arm), moved so its bounding box starts at (0, 0), carrying only the
    ports of `MZI_ARRAY_PINS`: the inputs `o1` (lower) and `o2` (upper)
    facing 180 degrees and the outputs `o4` (lower) and `o3` (upper) facing
    0 degrees, 291 um to the right. Builds a new component on every call and
    needs the generic PDK to be active.
    """
    return _lidar_macro_component(
        component="mzi",
        settings=MZI_ARRAY_SETTINGS,
        pins=MZI_ARRAY_PINS,
    )


INSTANCE_SPECS = (
    ("gc1", "clements_lidar_gc", "lidar_empty", 0.0, 800.0, 0, True),
    ("fanout_yb_0_0", "clements_lidar_mmi1x2", "lidar_empty", 100, 798.75, 0, False),
    ("fanout_yb_1_0", "clements_lidar_mmi1x2", "lidar_empty", 200, 748.75, 0, False),
    ("fanout_yb_1_1", "clements_lidar_mmi1x2", "lidar_empty", 200, 848.75, 0, False),
    ("fanout_yb_2_0", "clements_lidar_mmi1x2", "lidar_empty", 375.5, 648.75, 0, False),
    ("fanout_yb_2_1", "clements_lidar_mmi1x2", "lidar_empty", 375.5, 748.75, 0, False),
    ("fanout_yb_2_2", "clements_lidar_mmi1x2", "lidar_empty", 375.5, 848.75, 0, False),
    ("fanout_yb_2_3", "clements_lidar_mmi1x2", "lidar_empty", 375.5, 948.75, 0, False),
    ("mod_mzi1x2_0", "clements_lidar_mod_mzi1x2", "lidar_empty", 501.0, 450.0, 0, False),
    ("mod_mzi1x2_1", "clements_lidar_mod_mzi1x2", "lidar_empty", 501.0, 550.0, 0, False),
    ("mod_mzi1x2_2", "clements_lidar_mod_mzi1x2", "lidar_empty", 501.0, 650.0, 0, False),
    ("mod_mzi1x2_3", "clements_lidar_mod_mzi1x2", "lidar_empty", 501.0, 750.0, 0, False),
    ("mod_mzi1x2_4", "clements_lidar_mod_mzi1x2", "lidar_empty", 501.0, 850.0, 0, False),
    ("mod_mzi1x2_5", "clements_lidar_mod_mzi1x2", "lidar_empty", 501.0, 950.0, 0, False),
    ("mod_mzi1x2_6", "clements_lidar_mod_mzi1x2", "lidar_empty", 501.0, 1050.0, 0, False),
    ("mod_mzi1x2_7", "clements_lidar_mod_mzi1x2", "lidar_empty", 501.0, 1150.0, 0, False),
    ("mzi_array_0_mzi_0", "clements_lidar_mzi_array", "lidar_empty", 672.1, 622.125, 0, False),
    ("mzi_array_0_mzi_1", "clements_lidar_mzi_array", "lidar_empty", 672.1, 722.125, 0, False),
    ("mzi_array_0_mzi_2", "clements_lidar_mzi_array", "lidar_empty", 672.1, 822.125, 0, False),
    ("mzi_array_0_mzi_3", "clements_lidar_mzi_array", "lidar_empty", 672.1, 922.125, 0, False),
    ("mzi_array_1_mzi_0", "clements_lidar_mzi_array", "lidar_empty", 1043.1, 672.125, 0, False),
    ("mzi_array_1_mzi_1", "clements_lidar_mzi_array", "lidar_empty", 1043.1, 772.125, 0, False),
    ("mzi_array_1_mzi_2", "clements_lidar_mzi_array", "lidar_empty", 1043.1, 872.125, 0, False),
    ("mzi_array_2_mzi_0", "clements_lidar_mzi_array", "lidar_empty", 1414.1, 622.125, 0, False),
    ("mzi_array_2_mzi_1", "clements_lidar_mzi_array", "lidar_empty", 1414.1, 722.125, 0, False),
    ("mzi_array_2_mzi_2", "clements_lidar_mzi_array", "lidar_empty", 1414.1, 822.125, 0, False),
    ("mzi_array_2_mzi_3", "clements_lidar_mzi_array", "lidar_empty", 1414.1, 922.125, 0, False),
    ("mzi_array_3_mzi_0", "clements_lidar_mzi_array", "lidar_empty", 1785.1, 672.125, 0, False),
    ("mzi_array_3_mzi_1", "clements_lidar_mzi_array", "lidar_empty", 1785.1, 772.125, 0, False),
    ("mzi_array_3_mzi_2", "clements_lidar_mzi_array", "lidar_empty", 1785.1, 872.125, 0, False),
    ("mzi_array_4_mzi_0", "clements_lidar_mzi_array", "lidar_empty", 2156.1, 622.125, 0, False),
    ("mzi_array_4_mzi_1", "clements_lidar_mzi_array", "lidar_empty", 2156.1, 722.125, 0, False),
    ("mzi_array_4_mzi_2", "clements_lidar_mzi_array", "lidar_empty", 2156.1, 822.125, 0, False),
    ("mzi_array_4_mzi_3", "clements_lidar_mzi_array", "lidar_empty", 2156.1, 922.125, 0, False),
    ("mzi_array_5_mzi_0", "clements_lidar_mzi_array", "lidar_empty", 2527.1, 672.125, 0, False),
    ("mzi_array_5_mzi_1", "clements_lidar_mzi_array", "lidar_empty", 2527.1, 772.125, 0, False),
    ("mzi_array_5_mzi_2", "clements_lidar_mzi_array", "lidar_empty", 2527.1, 872.125, 0, False),
    ("mzi_array_6_mzi_0", "clements_lidar_mzi_array", "lidar_empty", 2898.1, 622.125, 0, False),
    ("mzi_array_6_mzi_1", "clements_lidar_mzi_array", "lidar_empty", 2898.1, 722.125, 0, False),
    ("mzi_array_6_mzi_2", "clements_lidar_mzi_array", "lidar_empty", 2898.1, 822.125, 0, False),
    ("mzi_array_6_mzi_3", "clements_lidar_mzi_array", "lidar_empty", 2898.1, 922.125, 0, False),
    ("mzi_array_7_mzi_0", "clements_lidar_mzi_array", "lidar_empty", 3269.1, 672.125, 0, False),
    ("mzi_array_7_mzi_1", "clements_lidar_mzi_array", "lidar_empty", 3269.1, 772.125, 0, False),
    ("mzi_array_7_mzi_2", "clements_lidar_mzi_array", "lidar_empty", 3269.1, 872.125, 0, False),
    ("gc_array_out_gc_0", "clements_lidar_gc", "lidar_empty", 4772.836, 437.127, 0, False),
    ("gc_array_out_gc_1", "clements_lidar_gc", "lidar_empty", 4772.836, 537.127, 0, False),
    ("gc_array_out_gc_2", "clements_lidar_gc", "lidar_empty", 4772.836, 637.127, 0, False),
    ("gc_array_out_gc_3", "clements_lidar_gc", "lidar_empty", 4772.836, 737.127, 0, False),
    ("gc_array_out_gc_4", "clements_lidar_gc", "lidar_empty", 4772.836, 837.127, 0, False),
    ("gc_array_out_gc_5", "clements_lidar_gc", "lidar_empty", 4772.836, 937.127, 0, False),
    ("gc_array_out_gc_6", "clements_lidar_gc", "lidar_empty", 4772.836, 1037.127, 0, False),
    ("gc_array_out_gc_7", "clements_lidar_gc", "lidar_empty", 4772.836, 1137.127, 0, False),
)

NET_SPECS = (
    ("n_0", "fanout_yb_0_0,o3", "fanout_yb_1_0,o1"),
    ("n_1", "fanout_yb_0_0,o2", "fanout_yb_1_1,o1"),
    ("n_2", "fanout_yb_1_0,o3", "fanout_yb_2_0,o1"),
    ("n_3", "fanout_yb_1_0,o2", "fanout_yb_2_1,o1"),
    ("n_4", "fanout_yb_1_1,o3", "fanout_yb_2_2,o1"),
    ("n_5", "fanout_yb_1_1,o2", "fanout_yb_2_3,o1"),
    ("n_6", "gc1,o1", "fanout_yb_0_0,o1"),
    ("n_7", "fanout_yb_2_0,o3", "mod_mzi1x2_0,o1"),
    ("n_8", "fanout_yb_2_0,o2", "mod_mzi1x2_1,o1"),
    ("n_9", "fanout_yb_2_1,o3", "mod_mzi1x2_2,o1"),
    ("n_10", "fanout_yb_2_1,o2", "mod_mzi1x2_3,o1"),
    ("n_11", "fanout_yb_2_2,o3", "mod_mzi1x2_4,o1"),
    ("n_12", "fanout_yb_2_2,o2", "mod_mzi1x2_5,o1"),
    ("n_13", "fanout_yb_2_3,o3", "mod_mzi1x2_6,o1"),
    ("n_14", "fanout_yb_2_3,o2", "mod_mzi1x2_7,o1"),
    ("n_15", "mod_mzi1x2_0,o2", "mzi_array_0_mzi_0,o1"),
    ("n_16", "mod_mzi1x2_1,o2", "mzi_array_0_mzi_0,o2"),
    ("n_17", "mod_mzi1x2_2,o2", "mzi_array_0_mzi_1,o1"),
    ("n_18", "mod_mzi1x2_3,o2", "mzi_array_0_mzi_1,o2"),
    ("n_19", "mod_mzi1x2_4,o2", "mzi_array_0_mzi_2,o1"),
    ("n_20", "mod_mzi1x2_5,o2", "mzi_array_0_mzi_2,o2"),
    ("n_21", "mod_mzi1x2_6,o2", "mzi_array_0_mzi_3,o1"),
    ("n_22", "mod_mzi1x2_7,o2", "mzi_array_0_mzi_3,o2"),
    ("n_23", "mzi_array_0_mzi_0,o3", "mzi_array_1_mzi_0,o1"),
    ("n_24", "mzi_array_0_mzi_1,o4", "mzi_array_1_mzi_0,o2"),
    ("n_25", "mzi_array_0_mzi_1,o3", "mzi_array_1_mzi_1,o1"),
    ("n_26", "mzi_array_0_mzi_2,o4", "mzi_array_1_mzi_1,o2"),
    ("n_27", "mzi_array_0_mzi_2,o3", "mzi_array_1_mzi_2,o1"),
    ("n_28", "mzi_array_0_mzi_3,o4", "mzi_array_1_mzi_2,o2"),
    ("n_29", "mzi_array_0_mzi_0,o4", "mzi_array_2_mzi_0,o1"),
    ("n_30", "mzi_array_1_mzi_0,o4", "mzi_array_2_mzi_0,o2"),
    ("n_31", "mzi_array_1_mzi_0,o3", "mzi_array_2_mzi_1,o1"),
    ("n_32", "mzi_array_1_mzi_1,o4", "mzi_array_2_mzi_1,o2"),
    ("n_33", "mzi_array_1_mzi_1,o3", "mzi_array_2_mzi_2,o1"),
    ("n_34", "mzi_array_1_mzi_2,o4", "mzi_array_2_mzi_2,o2"),
    ("n_35", "mzi_array_1_mzi_2,o3", "mzi_array_2_mzi_3,o1"),
    ("n_36", "mzi_array_0_mzi_3,o3", "mzi_array_2_mzi_3,o2"),
    ("n_37", "mzi_array_2_mzi_0,o3", "mzi_array_3_mzi_0,o1"),
    ("n_38", "mzi_array_2_mzi_1,o4", "mzi_array_3_mzi_0,o2"),
    ("n_39", "mzi_array_2_mzi_1,o3", "mzi_array_3_mzi_1,o1"),
    ("n_40", "mzi_array_2_mzi_2,o4", "mzi_array_3_mzi_1,o2"),
    ("n_41", "mzi_array_2_mzi_2,o3", "mzi_array_3_mzi_2,o1"),
    ("n_42", "mzi_array_2_mzi_3,o4", "mzi_array_3_mzi_2,o2"),
    ("n_43", "mzi_array_2_mzi_0,o4", "mzi_array_4_mzi_0,o1"),
    ("n_44", "mzi_array_3_mzi_0,o4", "mzi_array_4_mzi_0,o2"),
    ("n_45", "mzi_array_3_mzi_0,o3", "mzi_array_4_mzi_1,o1"),
    ("n_46", "mzi_array_3_mzi_1,o4", "mzi_array_4_mzi_1,o2"),
    ("n_47", "mzi_array_3_mzi_1,o3", "mzi_array_4_mzi_2,o1"),
    ("n_48", "mzi_array_3_mzi_2,o4", "mzi_array_4_mzi_2,o2"),
    ("n_49", "mzi_array_3_mzi_2,o3", "mzi_array_4_mzi_3,o1"),
    ("n_50", "mzi_array_2_mzi_3,o3", "mzi_array_4_mzi_3,o2"),
    ("n_51", "mzi_array_4_mzi_0,o3", "mzi_array_5_mzi_0,o1"),
    ("n_52", "mzi_array_4_mzi_1,o4", "mzi_array_5_mzi_0,o2"),
    ("n_53", "mzi_array_4_mzi_1,o3", "mzi_array_5_mzi_1,o1"),
    ("n_54", "mzi_array_4_mzi_2,o4", "mzi_array_5_mzi_1,o2"),
    ("n_55", "mzi_array_4_mzi_2,o3", "mzi_array_5_mzi_2,o1"),
    ("n_56", "mzi_array_4_mzi_3,o4", "mzi_array_5_mzi_2,o2"),
    ("n_57", "mzi_array_4_mzi_0,o4", "mzi_array_6_mzi_0,o1"),
    ("n_58", "mzi_array_5_mzi_0,o4", "mzi_array_6_mzi_0,o2"),
    ("n_59", "mzi_array_5_mzi_0,o3", "mzi_array_6_mzi_1,o1"),
    ("n_60", "mzi_array_5_mzi_1,o4", "mzi_array_6_mzi_1,o2"),
    ("n_61", "mzi_array_5_mzi_1,o3", "mzi_array_6_mzi_2,o1"),
    ("n_62", "mzi_array_5_mzi_2,o4", "mzi_array_6_mzi_2,o2"),
    ("n_63", "mzi_array_5_mzi_2,o3", "mzi_array_6_mzi_3,o1"),
    ("n_64", "mzi_array_4_mzi_3,o3", "mzi_array_6_mzi_3,o2"),
    ("n_65", "mzi_array_6_mzi_0,o3", "mzi_array_7_mzi_0,o1"),
    ("n_66", "mzi_array_6_mzi_1,o4", "mzi_array_7_mzi_0,o2"),
    ("n_67", "mzi_array_6_mzi_1,o3", "mzi_array_7_mzi_1,o1"),
    ("n_68", "mzi_array_6_mzi_2,o4", "mzi_array_7_mzi_1,o2"),
    ("n_69", "mzi_array_6_mzi_2,o3", "mzi_array_7_mzi_2,o1"),
    ("n_70", "mzi_array_6_mzi_3,o4", "mzi_array_7_mzi_2,o2"),
    ("n_71", "mzi_array_6_mzi_0,o4", "gc_array_out_gc_0,o1"),
    ("n_72", "mzi_array_7_mzi_0,o4", "gc_array_out_gc_1,o1"),
    ("n_73", "mzi_array_7_mzi_0,o3", "gc_array_out_gc_2,o1"),
    ("n_74", "mzi_array_7_mzi_1,o4", "gc_array_out_gc_3,o1"),
    ("n_75", "mzi_array_7_mzi_1,o3", "gc_array_out_gc_4,o1"),
    ("n_76", "mzi_array_7_mzi_2,o4", "gc_array_out_gc_5,o1"),
    ("n_77", "mzi_array_7_mzi_2,o3", "gc_array_out_gc_6,o1"),
    ("n_78", "mzi_array_6_mzi_3,o3", "gc_array_out_gc_7,o1"),
)

NODE_TYPES = {
    "gc1": "input",
    "fanout_yb_0_0": "gate",
    "fanout_yb_1_0": "gate",
    "fanout_yb_1_1": "gate",
    "fanout_yb_2_0": "gate",
    "fanout_yb_2_1": "gate",
    "fanout_yb_2_2": "gate",
    "fanout_yb_2_3": "gate",
    "mod_mzi1x2_0": "gate",
    "mod_mzi1x2_1": "gate",
    "mod_mzi1x2_2": "gate",
    "mod_mzi1x2_3": "gate",
    "mod_mzi1x2_4": "gate",
    "mod_mzi1x2_5": "gate",
    "mod_mzi1x2_6": "gate",
    "mod_mzi1x2_7": "gate",
    "mzi_array_0_mzi_0": "gate",
    "mzi_array_0_mzi_1": "gate",
    "mzi_array_0_mzi_2": "gate",
    "mzi_array_0_mzi_3": "gate",
    "mzi_array_1_mzi_0": "gate",
    "mzi_array_1_mzi_1": "gate",
    "mzi_array_1_mzi_2": "gate",
    "mzi_array_2_mzi_0": "gate",
    "mzi_array_2_mzi_1": "gate",
    "mzi_array_2_mzi_2": "gate",
    "mzi_array_2_mzi_3": "gate",
    "mzi_array_3_mzi_0": "gate",
    "mzi_array_3_mzi_1": "gate",
    "mzi_array_3_mzi_2": "gate",
    "mzi_array_4_mzi_0": "gate",
    "mzi_array_4_mzi_1": "gate",
    "mzi_array_4_mzi_2": "gate",
    "mzi_array_4_mzi_3": "gate",
    "mzi_array_5_mzi_0": "gate",
    "mzi_array_5_mzi_1": "gate",
    "mzi_array_5_mzi_2": "gate",
    "mzi_array_6_mzi_0": "gate",
    "mzi_array_6_mzi_1": "gate",
    "mzi_array_6_mzi_2": "gate",
    "mzi_array_6_mzi_3": "gate",
    "mzi_array_7_mzi_0": "gate",
    "mzi_array_7_mzi_1": "gate",
    "mzi_array_7_mzi_2": "gate",
    "gc_array_out_gc_0": "output",
    "gc_array_out_gc_1": "output",
    "gc_array_out_gc_2": "output",
    "gc_array_out_gc_3": "output",
    "gc_array_out_gc_4": "output",
    "gc_array_out_gc_5": "output",
    "gc_array_out_gc_6": "output",
    "gc_array_out_gc_7": "output",
}

INTERNAL_DELAYS_UM = dict.fromkeys(NODE_TYPES, 0.0)


def build_schematic() -> Schematic:
    """Build the LiDAR Clements 8x8 benchmark schematic."""
    pdk = get_generic_pdk()
    pdk.activate()
    pdk.register_cells(
        clements_lidar_gc=clements_lidar_gc,
        clements_lidar_mmi1x2=clements_lidar_mmi1x2,
        clements_lidar_mod_mzi1x2=clements_lidar_mod_mzi1x2,
        clements_lidar_mzi_array=clements_lidar_mzi_array,
    )

    schematic = Schematic()

    for name, component, settings_group, x, y, rotation, mirror in INSTANCE_SPECS:
        schematic.add_instance(
            name,
            Instance(
                component=component,
                settings=dict(SETTINGS_BY_GROUP[settings_group]),
            ),
            Placement(x=x, y=y, port="sw", rotation=rotation, mirror=mirror),
        )

    for name, p1, p2 in NET_SPECS:
        schematic.add_net(Net(p1=p1, p2=p2, name=name))

    return schematic


if __name__ == "__main__":
    from photonic_router.records.layout_from_schematic import layout_from_schematic

    schematic = build_schematic()
    print("Schematic instances:", list(schematic.netlist.instances.keys()))
    print("Schematic placements:", list(schematic.placements.keys()))
    print("\nNets defined:")
    for net_name, bundle in schematic.netlist.routes.items():
        print(f"  - {net_name}: {bundle.links}")
    print(f"\nTotal nets: {len(schematic.netlist.routes)}")

    # Build placement-only layout from the schematic and open it in gdsfactory/KLayout.
    layout = layout_from_schematic(schematic)
    print(f"Opening unrouted benchmark layout: {layout.name}")
    layout.show()
