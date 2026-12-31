// Box3DTire, the raycast wheel on Box3D's tire joint, against the real wasm: a small car on four of them.

import { Quaternion, Vector3 } from "@babylonjs/core/Maths/math.vector";
import { PhysicsMotionType } from "@babylonjs/core/Physics/v2/IPhysicsEnginePlugin";
import { afterEach, describe, expect, it } from "vitest";
import { Box3DTire, type IBox3DTireOptions } from "../src/box3dTire";
import { CreateBoxBody, CreateWasmScene, type ITestBody, type IWasmScene } from "./wasmScene";

const Mass = 1000;
const Weight = Mass * 9.81;

let world: IWasmScene | undefined;
afterEach(() => {
    world?.dispose();
    world = undefined;
});

interface ICar {
    chassis: ITestBody;
    /** front left, front right, rear left, rear right */
    tires: Box3DTire[];
}

async function Car(options: Partial<IBox3DTireOptions> = {}, position = new Vector3(0, 1.2, 0), rotation = Quaternion.Identity()): Promise<ICar> {
    world = await CreateWasmScene();
    CreateBoxBody(world.scene, "ground", new Vector3(0, -0.5, 0), new Vector3(400, 1, 400), PhysicsMotionType.STATIC);
    const chassis = CreateBoxBody(world.scene, "chassis", position, new Vector3(1.6, 0.5, 3.6), PhysicsMotionType.DYNAMIC, Mass, { rotation });
    const tires = [
        [-0.8, 1.3],
        [0.8, 1.3],
        [-0.8, -1.3],
        [0.8, -1.3],
    ].map(
        ([x, z]) =>
            new Box3DTire(world!.plugin, chassis.body, { mount: new Vector3(x, -0.2, z), radius: 0.35, suspensionTravel: 0.3, restLength: 0.4, suspensionHertz: 2.5, ...options })
    );
    world.plugin.onBeforeWorldStepObservable.add((dt) => tires.forEach((tire) => tire.update(dt)));
    return { chassis, tires };
}

const Speed = (car: ICar) => car.chassis.body.getLinearVelocity().z;

describe("Box3DTire", () => {
    it("holds the car up on its springs, level, with the weight shared between the wheels", async () => {
        const { chassis, tires } = await Car();
        world!.step(200);
        const height = chassis.node.position.y;
        expect(height).toBeGreaterThan(0.56);
        expect(height).toBeLessThan(0.85);
        expect(Math.abs(chassis.node.rotationQuaternion!.w)).toBeGreaterThan(0.9999);
        const states = tires.map((tire) => tire.getState());
        expect(states.reduce((sum, state) => sum + state.normalForce, 0) / Weight).toBeCloseTo(1, 1);
        for (const [i, state] of states.entries()) {
            expect(tires[i].grounded).toBe(true);
            expect(tires[i].contactPoint.y).toBeCloseTo(0, 3);
            // the hub is a radius over the ground
            expect(height - 0.2 - state.suspensionLength).toBeCloseTo(0.35, 2);
        }
    });

    it("drives forward and back, turns its wheels with the ground, and brakes to a stop", async () => {
        const car = await Car();
        world!.step(120);
        car.tires.forEach((tire) => tire.setDriveForce(1000));
        world!.step(120);
        // 4 kN on a tonne for 2 s, less the rolling resistance
        expect(Speed(car)).toBeGreaterThan(6.5);
        expect(Speed(car)).toBeLessThan(8.1);
        expect(car.tires[0].spinSpeed).toBeCloseTo(Speed(car) / 0.35, 0);
        car.tires.forEach((tire) => {
            tire.setDriveForce(0);
            tire.setBrakeForce(5000);
        });
        world!.step(150);
        expect(Math.abs(Speed(car))).toBeLessThan(0.05);
        const parked = car.chassis.node.position.z;
        world!.step(120);
        expect(Math.abs(car.chassis.node.position.z - parked)).toBeLessThan(0.02);
        car.tires.forEach((tire) => {
            tire.setBrakeForce(0);
            tire.setDriveForce(-1000);
        });
        world!.step(60);
        expect(Speed(car)).toBeLessThan(-2);
    });

    it("steers the way its wheels point", async () => {
        const headings: number[] = [];
        for (const angle of [0.15, -0.15]) {
            world?.dispose();
            const car = await Car({ tireForceHeight: 0.3 });
            world!.step(60);
            car.chassis.body.setLinearVelocity(new Vector3(0, 0, 8));
            car.tires[0].setSteeringAngle(angle);
            car.tires[1].setSteeringAngle(angle);
            world!.step(60);
            headings.push(new Vector3(0, 0, 1).applyRotationQuaternion(car.chassis.node.rotationQuaternion!).x);
            // it is drawn turned the same way
            const [position, rotation] = [new Vector3(), new Quaternion()];
            car.tires[0].spinAngle = 0;
            car.tires[0].getWheelTransformToRef(position, rotation);
            expect(Math.sign(new Vector3(0, 0, 1).applyRotationQuaternion(rotation).x)).toBe(Math.sign(angle));
            expect(position.x).toBeCloseTo(-0.8, 5);
        }
        // Babylon is left handed, so a positive turn about +y is toward +x
        expect(headings[0]).toBeGreaterThan(0.2);
        expect(headings[1]).toBeCloseTo(-headings[0], 1);
    });

    it("grips sideways, up to its friction", async () => {
        const slide = async (lateralFriction: number) => {
            world?.dispose();
            const car = await Car({ lateralFriction, tireForceHeight: 0.35 });
            world!.step(120);
            car.chassis.body.setLinearVelocity(new Vector3(4, 0, 0));
            world!.step(45);
            return car.chassis.body.getLinearVelocity().x;
        };
        expect(Math.abs(await slide(0.9))).toBeLessThan(0.3);
        expect(await slide(0.05)).toBeGreaterThan(3);
    });

    it("lets go of the ground in the air and finds it again", async () => {
        const { chassis, tires } = await Car({}, new Vector3(0, 4, 0));
        world!.step(5);
        expect(tires.map((tire) => tire.grounded)).toEqual([false, false, false, false]);
        expect(tires[0].getState()).toEqual({ suspensionLength: 0.3, normalForce: 0, lateralForce: 0, rollingForce: 0, sliding: false });
        world!.step(240);
        expect(tires.every((tire) => tire.grounded)).toBe(true);
        expect(chassis.node.position.y).toBeGreaterThan(0.56);
    });

    it("lets a parked car sleep, and wakes it to drive off", async () => {
        const car = await Car({ suspensionDampingRatio: 1, bumpDampingRatio: 1 });
        const slot = world!.plugin._bodySlot(car.chassis.body);
        car.tires.forEach((tire) => tire.setBrakeForce(3000));
        world!.step(400);
        expect(world!.b3._bx_Body_IsAwake(slot)).toBe(0);
        car.tires.forEach((tire) => {
            tire.setBrakeForce(0);
            tire.setDriveForce(1000);
        });
        world!.step(60);
        expect(Speed(car)).toBeGreaterThan(2);
    });

    it("rides from one ground body to the next, and copes with either going away", async () => {
        const car = await Car();
        const plate = CreateBoxBody(world!.scene, "plate", new Vector3(0, 0, 12), new Vector3(8, 0.02, 10), PhysicsMotionType.STATIC);
        world!.step(120);
        const height = car.chassis.node.position.y;
        car.chassis.body.setLinearVelocity(new Vector3(0, 0, 6));
        world!.step(110);
        expect(car.tires[0].contactPoint.y).toBeCloseTo(0.01, 3);
        expect(Math.abs(car.chassis.node.position.y - height)).toBeLessThan(0.05);
        plate.body.dispose();
        world!.step(30);
        expect(car.tires.every((tire) => tire.grounded)).toBe(true);
        car.chassis.body.dispose();
        world!.step(5);
        car.tires.forEach((tire) => tire.dispose());
        world!.step(5);
    });
});
