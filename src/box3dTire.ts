// A wheel without a body, on Box3D's tire joint: a ray finds the ground under the wheel, and the joint holds the chassis
// up on a spring there, grips sideways and brakes. After the wagon in Box3D's samples (shared/wagon.c, Erin Catto, MIT),
// which casts the wheel's disc where this casts a ray, so a wheel here steps up a curb rather than climbing it.
// Box3D calls the tire joint experimental: it may change in later versions.
//
//   const tire = new Box3DTire(plugin, chassis, { mount: new Vector3(0.8, -0.3, 1.2), radius: 0.35 });
//   plugin.onBeforeWorldStepObservable.add((dt) => tire.update(dt));
//   tire.setDriveForce(throttle * 2000);

import { Quaternion, Vector3 } from "@babylonjs/core/Maths/math.vector.js";
import { type PhysicsBody } from "@babylonjs/core/Physics/v2/physicsBody.js";
import { type Box3DPlugin } from "./box3dPlugin.js";

/** bxJointType in wasm/box3d_shim.c */
const TireJointType = 10;
const FloatMax = 3.4028234663852886e38;
/** how far past full extension the ray reaches, so a landing wheel has its joint a step early */
const ReachMargin = 0.05;

const TireNativeExports = [
    "_bx_Body_ApplyForce", "_bx_Body_GetLocalPoint", "_bx_Body_GetPointVelocity", "_bx_Body_GetTransform", "_bx_Body_IsAwake",
    "_bx_Body_SetAwake", "_bx_CreateJoint", "_bx_DestroyJoint", "_bx_Joint_IsValid", "_bx_RayHitPointsF64Ptr", "_bx_RayHitsPtr",
    "_bx_Scratch", "_bx_ScratchF64", "_bx_TireJoint_GetState", "_bx_TireJoint_SetBrakeForce", "_bx_TireJoint_SetContact",
    "_bx_TireJoint_SetMount", "_bx_World_CastRay",
];

export interface IBox3DTireOptions {
    /** the wheel's hub at full compression, in the chassis body's space; the suspension extends down from it */
    mount: Vector3;
    /** the suspension's up, in the chassis body's space (default +y) */
    up?: Vector3;
    /** the way the wheel rolls with no steering, in the chassis body's space (default +z) */
    forward?: Vector3;
    /** the wheel's radius (default 0.5) */
    radius?: number;
    /** half the wheel's width, which rounds its edge when it leans (default 0) */
    halfWidth?: number;
    /** how far the suspension extends (default 0.1) */
    suspensionTravel?: number;
    /** the spring's rest length; longer than the travel preloads it (default the travel) */
    restLength?: number;
    /** the spring's stiffness in hertz (default 2) */
    suspensionHertz?: number;
    /** its damping ratio as it extends (default 0.5) */
    suspensionDampingRatio?: number;
    /** its damping ratio as it compresses (default 0.5) */
    bumpDampingRatio?: number;
    /** the most force the spring may use, in newtons (default no limit) */
    maxSuspensionForce?: number;
    /** the stiffness of the stop at full compression, in hertz (default 0, a rigid stop) */
    bumpStopHertz?: number;
    /** the stop's damping ratio (default 1) */
    bumpStopDampingRatio?: number;
    /** sideways friction (default 0.8) */
    lateralFriction?: number;
    /** friction the way the wheel rolls, which limits the brake and the drive force (default 0.8) */
    rollingFriction?: number;
    /** the drag of a rolling tire, as a fraction of its load (default 0.02) */
    rollingResistance?: number;
    /** how far above the ground the grip acts, which keeps a tall vehicle from rolling over (default 0) */
    tireForceHeight?: number;
    /** the steepest ground the wheel stands on, in radians from the chassis's up (default 1) */
    maxGroundAngle?: number;
    /** membership and collision masks of the ground ray, as in Babylon's raycasts (default everything) */
    membership?: number;
    collideWith?: number;
}

/**
 * One wheel of a raycast vehicle on Box3D's tire joint. Call {@link update} once per world step, before it.
 */
export class Box3DTire {
    /** whether the last update found ground under the wheel */
    public grounded = false;
    /** the ground point and normal the last update found, in world space */
    public readonly contactPoint = new Vector3();
    public readonly contactNormal = new Vector3(0, 1, 0);
    /** how far the wheel has turned about its axle, in radians, for drawing it */
    public spinAngle = 0;
    /** how fast it turns, in radians per second */
    public spinSpeed = 0;

    private readonly _up: Vector3;
    private readonly _forward: Vector3;
    private readonly _axle = new Vector3();
    private readonly _mount: Vector3;
    private readonly _frame = new Quaternion();
    private readonly _options: Required<Omit<IBox3DTireOptions, "mount" | "up" | "forward">>;
    private _joint = 0;
    private _groundSlot = 0;
    private _steering = 0;
    private _brakeForce = 0;
    private _driveForce = 0;
    private _mountChanged = false;
    private _wake = false;

    private readonly _position = new Vector3();
    private readonly _rotation = new Quaternion();
    private readonly _worldUp = new Vector3();
    private readonly _origin = new Vector3();
    private readonly _tmp = new Vector3();

    /**
     * @param _plugin the plugin the chassis lives in
     * @param chassis the vehicle's body, dynamic
     * @param options the wheel
     */
    public constructor(
        private readonly _plugin: Box3DPlugin,
        public readonly chassis: PhysicsBody,
        options: IBox3DTireOptions
    ) {
        const { b3 } = _plugin._native();
        const missing = TireNativeExports.filter((name) => typeof b3[name] !== "function");
        if (missing.length) {
            throw new Error(
                `Box3DTire: the module is missing ${missing.join(", ")}. box3d.js and box3d.wasm have to come from the same build as this babylon-box3d.`
            );
        }
        const suspensionTravel = options.suspensionTravel ?? 0.1;
        this._options = {
            radius: options.radius ?? 0.5,
            halfWidth: options.halfWidth ?? 0,
            suspensionTravel,
            restLength: options.restLength ?? suspensionTravel,
            suspensionHertz: options.suspensionHertz ?? 2,
            suspensionDampingRatio: options.suspensionDampingRatio ?? 0.5,
            bumpDampingRatio: options.bumpDampingRatio ?? 0.5,
            maxSuspensionForce: options.maxSuspensionForce ?? FloatMax,
            bumpStopHertz: options.bumpStopHertz ?? 0,
            bumpStopDampingRatio: options.bumpStopDampingRatio ?? 1,
            lateralFriction: options.lateralFriction ?? 0.8,
            rollingFriction: options.rollingFriction ?? 0.8,
            rollingResistance: options.rollingResistance ?? 0.02,
            tireForceHeight: options.tireForceHeight ?? 0,
            maxGroundAngle: options.maxGroundAngle ?? 1,
            membership: options.membership ?? ~0,
            collideWith: options.collideWith ?? ~0,
        };
        this._mount = options.mount.clone();
        this._up = (options.up ?? Vector3.UpReadOnly).normalizeToNew();
        const forward = (options.forward ?? new Vector3(0, 0, 1)).clone();
        this._forward = forward.subtract(this._up.scale(Vector3.Dot(forward, this._up))).normalize();
        this._updateFrame();
    }

    /** Turns the wheel about the suspension's up, in radians. */
    public setSteeringAngle(radians: number): void {
        if (radians !== this._steering) {
            this._steering = radians;
            this._updateFrame();
            this._mountChanged = true;
            this._wake = true;
        }
    }

    public getSteeringAngle(): number {
        return this._steering;
    }

    /** The brake's force in newtons. A tire slides rather than brake harder than its rolling friction allows. */
    public setBrakeForce(force: number): void {
        const clamped = Math.max(0, force);
        if (clamped !== this._brakeForce) {
            this._brakeForce = clamped;
            this._wake = true;
        }
    }

    public getBrakeForce(): number {
        return this._brakeForce;
    }

    /**
     * The engine's force on the chassis at the ground, in newtons along the way the wheel rolls, negative for reverse. It
     * acts each update the wheel is on the ground, up to what its load and rolling friction allow.
     */
    public setDriveForce(force: number): void {
        this._driveForce = force;
    }

    public getDriveForce(): number {
        return this._driveForce;
    }

    /**
     * Finds the ground under the wheel and sets up its joint for the next world step.
     * @param dt the step's time in seconds, what {@link Box3DPlugin.onBeforeWorldStepObservable} is notified with
     */
    public update(dt: number): void {
        const { b3, world } = this._plugin._native();
        const slot = this._plugin._bodySlot(this.chassis);
        if (!slot) {
            this._release();
            return;
        }
        if (!b3._bx_Body_IsAwake(slot)) {
            this.spinSpeed = 0;
            if (!this._wake && this._driveForce === 0) {
                // a parked vehicle costs nothing and keeps its joints
                return;
            }
            b3._bx_Body_SetAwake(slot, 1);
        }
        this._wake = false;

        this._readPose(b3, slot);
        const { radius, suspensionTravel } = this._options;
        this._up.applyRotationQuaternionToRef(this._rotation, this._worldUp);
        this._mount.applyRotationQuaternionToRef(this._rotation, this._origin);
        this._origin.addInPlace(this._position);
        // the ray starts a radius above the mount, so a wheel pressed past full compression still finds the surface
        const lift = radius;
        const reach = lift + suspensionTravel + radius + ReachMargin;
        const { _origin: o, _worldUp: up } = this;
        const hits = b3._bx_World_CastRay(
            world,
            o.x + lift * up.x,
            o.y + lift * up.y,
            o.z + lift * up.z,
            -reach * up.x,
            -reach * up.y,
            -reach * up.z,
            this._options.membership >>> 0,
            this._options.collideWith >>> 0,
            slot,
            0,
            1
        );
        this.grounded = false;
        let ground = 0;
        if (hits > 0) {
            const at = b3._bx_RayHitsPtr() >> 2;
            const point = b3._bx_RayHitPointsF64Ptr() >> 3;
            this.contactPoint.set(b3.HEAPF64[point], b3.HEAPF64[point + 1], b3.HEAPF64[point + 2]);
            this.contactNormal.set(b3.HEAPF32[at + 3], b3.HEAPF32[at + 4], b3.HEAPF32[at + 5]);
            ground = b3.HEAPF32[at + 7];
            // a hit where the ray starts has no surface to stand on
            this.grounded = ground > 0 && b3.HEAPF32[at + 6] > 0 && Vector3.Dot(this.contactNormal, up) >= Math.cos(this._options.maxGroundAngle);
        }
        this._updateSpin(b3, slot, dt);
        if (!this.grounded) {
            this._release();
            return;
        }
        this._updateJoint(b3, world, slot, ground);
        this._drive(b3, slot);
    }

    /**
     * The suspension's length and the tire's forces, in newtons, after the last world step. `sliding` says the friction
     * is at its limit. All zero, and the suspension at full travel, while the wheel is off the ground.
     */
    public getState(): { suspensionLength: number; normalForce: number; lateralForce: number; rollingForce: number; sliding: boolean } {
        const { b3 } = this._plugin._native();
        const { suspensionTravel } = this._options;
        if (!this._joint || !b3._bx_TireJoint_GetState(this._joint)) {
            return { suspensionLength: suspensionTravel, normalForce: 0, lateralForce: 0, rollingForce: 0, sliding: false };
        }
        const at = b3._bx_Scratch() >> 2;
        const s = b3.HEAPF32;
        return {
            suspensionLength: Math.max(0, Math.min(suspensionTravel, s[at])),
            normalForce: s[at + 1],
            lateralForce: s[at + 2],
            rollingForce: s[at + 3],
            sliding: s[at + 4] !== 0,
        };
    }

    /**
     * Where to draw the wheel, in the chassis body's space: its hub, and its rotation from a wheel modelled with its axle
     * along x, rolling along +z with +y up.
     */
    public getWheelTransformToRef(position: Vector3, rotation: Quaternion): void {
        this._up.scaleToRef(-this.getState().suspensionLength, position);
        position.addInPlace(this._mount);
        const forward = Vector3.Cross(this._up, this._axle);
        const right = Vector3.Cross(this._up, forward);
        Quaternion.RotationQuaternionFromAxisToRef(right, this._up, forward, rotation);
        const spin = Quaternion.RotationAxis(Vector3.RightReadOnly, this.spinAngle);
        rotation.multiplyInPlace(spin);
    }

    /** Lets go of the ground and stops updating it; the chassis stays. */
    public dispose(): void {
        this._release();
        this.grounded = false;
    }

    /** Frame B: x the suspension's up, z the axle, y between them. */
    private _updateFrame(): void {
        const forward = this._forward.applyRotationQuaternion(Quaternion.RotationAxis(this._up, this._steering));
        // up x axle is forward, the way Box3D's tire rolls
        Vector3.CrossToRef(forward, this._up, this._axle);
        const y = Vector3.Cross(this._axle, this._up);
        Quaternion.RotationQuaternionFromAxisToRef(this._up, y, this._axle, this._frame);
    }

    private _readPose(b3: any, slot: number): void {
        b3._bx_Body_GetTransform(slot);
        const at = b3._bx_Scratch() >> 2;
        const p = b3._bx_ScratchF64() >> 3;
        this._position.set(b3.HEAPF64[p], b3.HEAPF64[p + 1], b3.HEAPF64[p + 2]);
        this._rotation.set(b3.HEAPF32[at + 3], b3.HEAPF32[at + 4], b3.HEAPF32[at + 5], b3.HEAPF32[at + 6]);
    }

    /** The way the wheel rolls in world space. */
    private _rollingDirection(): Vector3 {
        return Vector3.Cross(this._up, this._axle).applyRotationQuaternionInPlace(this._rotation);
    }

    private _updateSpin(b3: any, slot: number, dt: number): void {
        const state = this.getState();
        if (this.grounded) {
            // the wheel turns with the ground under it, unless the brake has locked it
            const { x, y, z } = this.contactPoint;
            b3._bx_Body_GetPointVelocity(slot, x, y, z);
            const at = b3._bx_Scratch() >> 2;
            this._tmp.set(b3.HEAPF32[at], b3.HEAPF32[at + 1], b3.HEAPF32[at + 2]);
            const speed = Vector3.Dot(this._tmp, this._rollingDirection());
            this.spinSpeed = state.sliding && this._brakeForce > 0 ? 0 : speed / this._options.radius;
        }
        this.spinAngle = (this.spinAngle + this.spinSpeed * dt) % (2 * Math.PI);
    }

    private _updateJoint(b3: any, world: number, slot: number, ground: number): void {
        const { x, y, z } = this.contactPoint;
        const n = this.contactNormal;
        b3._bx_Body_GetLocalPoint(ground, x, y, z);
        const at = b3._bx_Scratch() >> 2;
        const px = b3.HEAPF32[at];
        const py = b3.HEAPF32[at + 1];
        const pz = b3.HEAPF32[at + 2];

        const valid = this._joint !== 0 && b3._bx_Joint_IsValid(this._joint) !== 0;
        if (valid && this._groundSlot === ground) {
            b3._bx_TireJoint_SetContact(this._joint, px, py, pz, n.x, n.y, n.z);
            if (this._mountChanged) {
                b3.HEAPF32.set(this._mountFrame(), b3._bx_Scratch() >> 2);
                b3._bx_TireJoint_SetMount(this._joint);
                this._mountChanged = false;
            }
            b3._bx_TireJoint_SetBrakeForce(this._joint, this._brakeForce);
            return;
        }

        // another ground body needs a new joint. The impulses carry over, so the wheel does not drop.
        let impulses = [0, 0, 0, 0];
        if (valid && b3._bx_TireJoint_GetState(this._joint)) {
            const s = b3._bx_Scratch() >> 2;
            impulses = Array.from(b3.HEAPF32.subarray(s + 5, s + 9));
        }
        this._release();
        const o = this._options;
        b3.HEAPF32.set(
            [
                px, py, pz, 0, 0, 0, 1,
                ...this._mountFrame(),
                n.x, n.y, n.z,
                o.radius, o.halfWidth, o.suspensionTravel, o.restLength,
                o.suspensionHertz, o.suspensionDampingRatio, o.bumpDampingRatio, o.maxSuspensionForce,
                o.bumpStopHertz, o.bumpStopDampingRatio,
                o.lateralFriction, o.rollingFriction, o.rollingResistance,
                this._brakeForce, o.tireForceHeight,
                ...impulses,
            ],
            b3._bx_Scratch() >> 2
        );
        // the chassis still collides with the ground under it
        this._joint = b3._bx_CreateJoint(world, TireJointType, ground, slot, 1, 0);
        this._groundSlot = ground;
        this._mountChanged = false;
    }

    private _mountFrame(): number[] {
        const { _mount: m, _frame: q } = this;
        return [m.x, m.y, m.z, q.x, q.y, q.z, q.w];
    }

    private _drive(b3: any, slot: number): void {
        if (this._driveForce === 0) {
            return;
        }
        const limit = this._options.rollingFriction * this.getState().normalForce;
        const force = Math.max(-limit, Math.min(limit, this._driveForce));
        // along the ground, at the height the tire's grip acts
        const n = this.contactNormal;
        const direction = this._rollingDirection();
        direction.subtractInPlace(n.scaleToRef(Vector3.Dot(direction, n), this._tmp)).normalize();
        const h = this._options.tireForceHeight;
        const p = this.contactPoint;
        b3._bx_Body_ApplyForce(slot, force * direction.x, force * direction.y, force * direction.z, p.x + h * n.x, p.y + h * n.y, p.z + h * n.z);
    }

    private _release(): void {
        if (this._joint) {
            this._plugin._destroyExtraJoint(this._joint);
        }
        this._joint = 0;
        this._groundSlot = 0;
    }
}
