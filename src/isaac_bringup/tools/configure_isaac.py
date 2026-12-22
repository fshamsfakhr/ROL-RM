"""One-time Isaac setup for the wrist-mounted RealSense D455."""
from collections import defaultdict
from pathlib import Path

import omni.graph.core as og
import omni.usd
from pxr import Sdf, Usd
import usdrt.Sdf

ROBOT = "/World/fr3"
HOUSING = ROBOT + "/fr3_hand/rsd455/RSD455"
CAMERAS = {
    "color": HOUSING + "/Camera_OmniVision_OV9782_Color",
    "depth": HOUSING + "/Camera_Pseudo_Depth",
}
RGBD_GRAPH = "/World/ROS_RealSenseCameraRGBD"
TF_GRAPH = "/World/ROS_RealSenseCameraTF"


def configure():
    stage = omni.usd.get_context().get_stage()
    root = stage.GetRootLayer()
    relative_path = "cameras/primary.usda"
    layer_path = Path(root.realPath).parent / relative_path
    if stage.GetPrimAtPath(RGBD_GRAPH) and stage.GetPrimAtPath(TF_GRAPH):
        print("RealSense camera graphs are already installed.")
        return
    for path in CAMERAS.values():
        if not stage.GetPrimAtPath(path):
            raise RuntimeError(f"Missing attached camera: {path}")
    # Add the sublayer to the saved root without persisting unsaved stage edits.
    saved_root = Sdf.Layer.OpenAsAnonymous(root.realPath)
    layer_path.parent.mkdir(exist_ok=True)
    layer = Sdf.Layer.FindOrOpen(str(layer_path)) or Sdf.Layer.CreateNew(str(layer_path))
    if relative_path not in root.subLayerPaths:
        root.subLayerPaths.append(relative_path)
    keys = og.Controller.Keys
    nodes = [("Tick", "omni.graph.action.OnPlaybackTick"),
             ("Context", "isaacsim.ros2.bridge.ROS2Context")]
    links, values = [], [("Context.inputs:useDomainIDEnvVar", True)]
    for channel, camera_path in CAMERAS.items():
        product = channel + "Render"
        nodes.append((product, "isaacsim.core.nodes.IsaacCreateRenderProduct"))
        links.append(("Tick.outputs:tick", product + ".inputs:execIn"))
        values.extend([(product + ".inputs:cameraPrim", [usdrt.Sdf.Path(camera_path)]),
                       (product + ".inputs:width", 640), (product + ".inputs:height", 480)])
        outputs = [("Image", "image_raw", "rgb" if channel == "color" else "depth"),
                   ("Info", "camera_info", None)]
        if channel == "depth":
            outputs.append(("Points", "points_raw", "depth_pcl"))
        for suffix, topic, kind in outputs:
            name = channel + suffix
            node_type = "ROS2CameraInfoHelper" if kind is None else "ROS2CameraHelper"
            nodes.append((name, "isaacsim.ros2.bridge." + node_type))
            links.extend([(product + ".outputs:execOut", name + ".inputs:execIn"),
                          (product + ".outputs:renderProductPath", name + ".inputs:renderProductPath"),
                          ("Context.outputs:context", name + ".inputs:context")])
            values.extend([(name + ".inputs:nodeNamespace", "fr3_realsense_camera/" + channel),
                           (name + ".inputs:frameId", f"fr3_realsense_camera_{channel}_optical_frame"),
                           (name + ".inputs:topicName", topic),
                           (name + ".inputs:frameSkipCount", 0),
                           (name + ".inputs:resetSimulationTimeOnStop", True),
                           (name + ".inputs:useSystemTime", False)])
            if kind:
                values.append((name + ".inputs:type", kind))
    with Usd.EditContext(stage, layer):
        og.Controller.edit({"graph_path": RGBD_GRAPH, "evaluator_name": "execution"},
                           {keys.CREATE_NODES: nodes, keys.CONNECT: links, keys.SET_VALUES: values})

        # Group joints by their parent link to preserve the connected
        # physical chain. Expanding the articulation root would flatten the TFs.
        parents = {ROBOT + "/fr3_link0": None}
        parents.update({f"{ROBOT}/fr3_link{i}": f"{ROBOT}/fr3_link{i-1}" for i in range(1, 9)})
        parents[ROBOT + "/fr3_hand"] = ROBOT + "/fr3_link8"
        parents.update({ROBOT + "/" + name: ROBOT + "/fr3_hand"
                        for name in ("fr3_leftfinger", "fr3_rightfinger", "fr3_hand_tcp")})
        parents[HOUSING] = ROBOT + "/fr3_hand"
        parents.update({path: HOUSING for path in CAMERAS.values()})
        frames = {path: path.rsplit("/", 1)[-1] for path in parents}
        frames[HOUSING] = "realsense_camera_RSD455"
        frames.update({path: f"fr3_realsense_camera_{channel}_optical_frame"
                       for channel, path in CAMERAS.items()})
        for path in [HOUSING, *CAMERAS.values()]:
            stage.GetPrimAtPath(path).CreateAttribute(
                "isaac:nameOverride", Sdf.ValueTypeNames.String, custom=True).Set(frames[path])
        groups = defaultdict(list)
        for child, parent in parents.items():
            groups[parent].append(child)
        nodes = [("Tick", "omni.graph.action.OnPlaybackTick"),
                 ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                 ("Time", "isaacsim.core.nodes.IsaacReadSimulationTime")]
        links = []
        values = [("Context.inputs:useDomainIDEnvVar", True), ("Time.inputs:resetOnStop", True)]
        for index, (parent, targets) in enumerate(groups.items()):
            compute, publish = f"Compute{index}", f"Publish{index}"
            nodes.extend([(compute, "isaacsim.core.nodes.IsaacComputeTransformTree"),
                          (publish, "isaacsim.ros2.bridge.ROS2PublishTransformTree")])
            links.extend([("Tick.outputs:tick", compute + ".inputs:execIn"),
                          (compute + ".outputs:execOut", publish + ".inputs:execIn"),
                          ("Context.outputs:context", publish + ".inputs:context"),
                          ("Time.outputs:simulationTime", publish + ".inputs:timeStamp")])
            links.extend((compute + ".outputs:" + field, publish + ".inputs:" + field)
                         for field in ("parentFrames", "childFrames", "translations", "orientations"))
            values.extend([(compute + ".inputs:targetPrims", [usdrt.Sdf.Path(p) for p in targets]),
                           (publish + ".inputs:topicName", "/tf"),
                           (publish + ".inputs:staticPublisher", False)])
            if parent:
                values.append((compute + ".inputs:parentPrim", [usdrt.Sdf.Path(parent)]))
        # Native Isaac TF computation applies the USD-camera-to-optical Rx(pi).
        og.Controller.edit({"graph_path": TF_GRAPH, "evaluator_name": "execution"},
                           {keys.CREATE_NODES: nodes, keys.CONNECT: links, keys.SET_VALUES: values})
    layer.Save()
    if relative_path not in saved_root.subLayerPaths:
        saved_root.subLayerPaths.append(relative_path)
        saved_root.Export(root.realPath)
    print("RealSense RGB, depth, point cloud and world TF graphs installed.")


if __name__ == "__main__":
    configure()
