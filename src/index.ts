// babylon-box3d: Box3D physics for Babylon.js.
//
//   import { Box3D, Box3DPlugin } from "babylon-box3d";
//   const box3d = await Box3D();
//   scene.enablePhysics(new Vector3(0, -9.81, 0), new Box3DPlugin(true, box3d));

// the .js extension keeps the emitted dist/index.js importable by plain node ESM, not just by bundlers
export {
    BOX3D_HEIGHT_FIELD_HOLE,
    Box3DPlugin,
    Box3DWheelJoint,
    type IBox3DBuoyancyOptions,
    type IBox3DHitEvent,
    type IBox3DMotionLocks,
    type IBox3DPluginOptions,
    type IBox3DWheelJointOptions,
    type IBox3DWindOptions,
} from "./box3dPlugin.js";
export { Box3DTire, type IBox3DTireOptions } from "./box3dTire.js";
export {
    Box3DDynamicMover,
    Box3DGeometricMover,
    type IBox3DDynamicMoverOptions,
    type IBox3DGeometricMoverOptions,
    type IBox3DMoverGround,
    type IBox3DMoverPlane,
    type IBox3DMoverProbe,
} from "./box3dMovers.js";
export { default as Box3D } from "babylon-box3d/wasm";
export type { Box3DModule, Box3DModuleOptions, Box3DExports, Box3DHeap } from "babylon-box3d/wasm";
export { CanUseBox3DThreads, LoadBox3D, type ILoadBox3DOptions } from "./loadBox3D.js";
export { BOX3D_SNAPSHOT_CHUNK, RestoreBox3D, SnapshotBox3D, type IBox3DSnapshot } from "./box3dSnapshot.js";
