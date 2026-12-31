// What came with Box3D 804557e, against the real wasm: motion locks on the lock joint, buoyancy, wind, the velocities
// on hit events, and a hinge spring that gives up at its maximum torque.

import { Vector3 } from "@babylonjs/core/Maths/math.vector";
import { PhysicsConstraintAxis, PhysicsConstraintMotorType, PhysicsEventType, PhysicsMotionType } from "@babylonjs/core/Physics/v2/IPhysicsEnginePlugin";
import { Physics6DoFConstraint } from "@babylonjs/core/Physics/v2/physicsConstraint";
import { afterEach, describe, expect, it } from "vitest";
import { type IBox3DHitEvent } from "../src/box3dPlugin";
import { CreateBoxBody, CreateWasmScene, type IWasmScene } from "./wasmScene";

const { DYNAMIC, STATIC } = PhysicsMotionType;
const Cube = new Vector3(1, 1, 1);

let world: IWasmScene | undefined;
afterEach(() => {
    world?.dispose();
    world = undefined;
});

describe("motion locks", () => {
    it("hold a body on the locked axes and leave it free on the others", async () => {
        world = await CreateWasmScene();
        const { node, body } = CreateBoxBody(world.scene, "box", new Vector3(1, 10, 2), Cube, DYNAMIC, 5);
        const locks = { linearZ: true, angularX: true, angularY: true };
        world.plugin.setMotionLocks(body, locks);
        expect(world.plugin.getMotionLocks(body)).toEqual({ linearX: false, linearY: false, angularZ: false, ...locks });
        body.applyImpulse(new Vector3(10, 0, 25), new Vector3(1, 10.4, 2.3));
        world.step(60);
        expect(Math.abs(node.position.z - 2)).toBeLessThan(0.01);
        expect(node.position.x).toBeCloseTo(3, 1);
        expect(node.position.y).toBeLessThan(6);
        const spin = body.getAngularVelocity();
        expect(Math.abs(spin.x)).toBeLessThan(0.01);
        expect(Math.abs(spin.y)).toBeLessThan(0.01);
        expect(Math.abs(spin.z)).toBeGreaterThan(0.5);
    });

    it("hold a body where it is put later, and let go when they are cleared", async () => {
        world = await CreateWasmScene();
        const { node, body } = CreateBoxBody(world.scene, "box", new Vector3(0, 5, 0), Cube, DYNAMIC, 5);
        const all = { linearX: true, linearY: true, linearZ: true, angularX: true, angularY: true, angularZ: true };
        world.plugin.setMotionLocks(body, all);
        world.step(30);
        expect(node.position.y).toBeCloseTo(5, 2);
        body.disablePreStep = false;
        node.position.set(4, 8, -3);
        world.step(1);
        body.disablePreStep = true;
        world.step(60);
        expect(Vector3.Distance(node.position, new Vector3(4, 8, -3))).toBeLessThan(0.01);
        world.plugin.setMotionLocks(body, {});
        world.step(30);
        expect(node.position.y).toBeLessThan(7.5);
    });

    it("hold under a change of mass, and go with the body", async () => {
        world = await CreateWasmScene();
        const { node, body } = CreateBoxBody(world.scene, "box", new Vector3(0, 5, 0), Cube, DYNAMIC, 5);
        world.plugin.setMotionLocks(body, { linearY: true });
        body.setMassProperties({ mass: 50, centerOfMass: new Vector3(0, 0.25, 0) });
        world.step(60);
        expect(Math.abs(node.position.y - 5)).toBeLessThan(0.01);
        body.dispose();
        world.step(5);
        // the slot is free for another body, which is not locked
        const next = CreateBoxBody(world.scene, "next", new Vector3(0, 5, 0), Cube, DYNAMIC, 5);
        world.step(30);
        expect(next.node.position.y).toBeLessThan(4.5);
    });

    it("say so when asked for one angular axis alone, which Box3D cannot lock", async () => {
        world = await CreateWasmScene();
        const { body } = CreateBoxBody(world.scene, "box", Vector3.Zero(), Cube, DYNAMIC, 5);
        expect(() => world!.plugin.setMotionLocks(body, { angularX: true })).toThrow(/one angular axis/);
    });
});

describe("buoyancy", () => {
    it("floats a body half as dense as the water half under, and sinks a dense one", async () => {
        world = await CreateWasmScene();
        const light = CreateBoxBody(world.scene, "light", new Vector3(0, 1, 0), Cube, DYNAMIC, 500);
        const heavy = CreateBoxBody(world.scene, "heavy", new Vector3(5, 1, 0), Cube, DYNAMIC, 3000);
        const { plugin } = world;
        plugin.onBeforeWorldStepObservable.add(() => {
            for (const { body } of [light, heavy]) {
                plugin.applyBuoyancy(body, { surface: Vector3.Zero(), linearDrag: 3, angularDrag: 3 });
            }
        });
        world.step(900);
        expect(Math.abs(light.node.position.y)).toBeLessThan(0.05);
        expect(heavy.node.position.y).toBeLessThan(-5);
    });

    it("carries a body with the current", async () => {
        world = await CreateWasmScene();
        const { body } = CreateBoxBody(world.scene, "box", Vector3.Zero(), Cube, DYNAMIC, 500);
        const { plugin } = world;
        plugin.onBeforeWorldStepObservable.add(() => plugin.applyBuoyancy(body, { surface: Vector3.Zero(), velocity: new Vector3(2, 0, 0), linearDrag: 3 }));
        world.step(300);
        expect(body.getLinearVelocity().x).toBeGreaterThan(1.5);
        expect(body.getLinearVelocity().x).toBeLessThan(2.1);
    });
});

describe("wind", () => {
    it("pushes a body its way, a wide one more, and never past its own speed", async () => {
        world = await CreateWasmScene(Vector3.Zero());
        const wide = CreateBoxBody(world.scene, "wide", Vector3.Zero(), new Vector3(0.1, 2, 2), DYNAMIC, 1);
        const narrow = CreateBoxBody(world.scene, "narrow", new Vector3(0, 0, 10), new Vector3(0.1, 0.5, 0.5), DYNAMIC, 1);
        const { plugin } = world;
        const wind = new Vector3(8, 0, 0);
        plugin.onBeforeWorldStepObservable.add(() => [wide, narrow].forEach(({ body }) => plugin.applyWind(body, wind)));
        world.step(5);
        const [fast, slow] = [wide.body.getLinearVelocity().x, narrow.body.getLinearVelocity().x];
        expect(slow).toBeGreaterThan(0);
        expect(fast).toBeGreaterThan(slow);
        world.step(1200);
        expect(wide.body.getLinearVelocity().x).toBeGreaterThan(4);
        expect(wide.body.getLinearVelocity().x).toBeLessThan(8.01);
    });
});

describe("hit events", () => {
    it("carry the velocities from before the hit, from each body's side", async () => {
        world = await CreateWasmScene(Vector3.Zero());
        const a = CreateBoxBody(world.scene, "a", new Vector3(-2, 0, 0), Cube, DYNAMIC, 1);
        const b = CreateBoxBody(world.scene, "b", new Vector3(2, 0, 0), Cube, DYNAMIC, 1);
        a.body.setLinearVelocity(new Vector3(6, 0, 0));
        b.body.setLinearVelocity(new Vector3(-3, 0, 0));
        const hits: IBox3DHitEvent[] = [];
        for (const { body } of [a, b]) {
            body.setCollisionCallbackEnabled(true);
            body.getCollisionObservable().add((event) => {
                if (event.type === PhysicsEventType.COLLISION_CONTINUED) {
                    const hit = event as IBox3DHitEvent;
                    hits.push({ ...hit, colliderVelocity: hit.colliderVelocity.clone(), collidedAgainstVelocity: hit.collidedAgainstVelocity.clone() });
                }
            });
        }
        world.step(60);
        for (const { body } of [a, b]) {
            const hit = hits.find((event) => event.collider === body)!;
            expect(hit).toBeDefined();
            const [mine, other] = body === a.body ? [6, -3] : [-3, 6];
            expect(hit.colliderVelocity.x).toBeCloseTo(mine, 3);
            expect(hit.collidedAgainstVelocity.x).toBeCloseTo(other, 3);
            expect(hit.colliderAngularVelocity.length()).toBeLessThan(1e-3);
        }
        expect(a.body.getLinearVelocity().x).toBeLessThan(3);
    });
});

describe("a hinge's POSITION motor", () => {
    /** The angle a 1 m arm, held out level by a motor on its hinge, comes to rest at (0 is where the motor wants it). */
    async function Droop(maxForce: number): Promise<number> {
        world?.dispose();
        world = await CreateWasmScene();
        const post = CreateBoxBody(world.scene, "post", new Vector3(0, 5, 0), new Vector3(0.1, 0.1, 0.1), STATIC);
        const arm = CreateBoxBody(world.scene, "arm", new Vector3(0.5, 5, 0), new Vector3(1, 0.1, 0.1), DYNAMIC, 2);
        arm.body.setAngularDamping(2);
        const axis = { axisA: new Vector3(0, 0, 1), axisB: new Vector3(0, 0, 1), perpAxisA: new Vector3(0, 1, 0), perpAxisB: new Vector3(0, 1, 0) };
        const hinge = new Physics6DoFConstraint(
            { pivotA: Vector3.Zero(), pivotB: new Vector3(-0.5, 0, 0), ...axis, collision: false },
            [
                { axis: PhysicsConstraintAxis.LINEAR_X, minLimit: 0, maxLimit: 0 },
                { axis: PhysicsConstraintAxis.LINEAR_Y, minLimit: 0, maxLimit: 0 },
                { axis: PhysicsConstraintAxis.LINEAR_Z, minLimit: 0, maxLimit: 0 },
                { axis: PhysicsConstraintAxis.ANGULAR_Y, minLimit: 0, maxLimit: 0 },
                { axis: PhysicsConstraintAxis.ANGULAR_Z, minLimit: 0, maxLimit: 0 },
            ],
            world.scene
        );
        post.body.addConstraint(arm.body, hinge);
        hinge.setAxisMotorType(PhysicsConstraintAxis.ANGULAR_X, PhysicsConstraintMotorType.POSITION);
        hinge.setAxisMotorTarget(PhysicsConstraintAxis.ANGULAR_X, 0);
        hinge.setAxisMotorMaxForce(PhysicsConstraintAxis.ANGULAR_X, maxForce);
        world.step(400);
        expect(Vector3.Distance(arm.node.position, new Vector3(0, 5, 0))).toBeCloseTo(0.5, 2);
        const q = arm.node.rotationQuaternion!;
        return Math.abs(2 * Math.atan2(q.z, q.w));
    }

    it("holds its load up to maxForce and lets it down past that", async () => {
        // the arm weighs 19.6 N at half a metre: 9.8 N m
        expect(await Droop(200)).toBeLessThan(0.2);
        expect(await Droop(2)).toBeGreaterThan(1);
    });
});
