import { describe, it, expect } from "vitest";
import Ajv from "ajv";

import { Vec2 } from "../common/Vec2";
import { World } from "../dynamics/World";
import { Body } from "../dynamics/Body";
import { BoxShape } from "../collision/shape/BoxShape";
import { Serializer } from "../serializer/index";
import { Settings } from "../Settings";
import schema from "../serializer/schema.json";

import "../collision/shape/CollidePolygon";

type TracePoint = { frame: number; x: number; vx: number };

/**
 * A static beam (half-width 0.2, half-height 2, centered at x = 0.8) and a
 * dynamic non-rotating box (half extents 0.3, density 1, mass 0.36) starting
 * at the origin, in a world without gravity. Both surfaces have restitution 1
 * and no friction.
 *
 * A buffer beam sets restitutionThreshold to 0, so even a slow impact is
 * elastic; a normal beam keeps the default threshold (1 m/s), so impacts
 * slower than that are treated as inelastic and the box rests against it.
 */
function run(speed: number, dt: number, frames: number, buffer: boolean): { world: World; mass: number; trace: TracePoint[] } {
  const world = new World();
  world.setGravity(new Vec2(0, 0));

  const beam = world.createBody({ type: Body.STATIC, position: new Vec2(0.8, 0) });
  beam.createFixture(new BoxShape(0.2, 2), {
    friction: 0,
    restitution: 1,
    restitutionThreshold: buffer ? 0 : 1,
  });

  const box = world.createBody({
    type: Body.DYNAMIC,
    position: new Vec2(0, 0),
    fixedRotation: true,
    linearVelocity: new Vec2(speed, 0),
  });
  box.createFixture(new BoxShape(0.3, 0.3), { density: 1, friction: 0, restitution: 1 });

  const trace: TracePoint[] = [];
  for (let frame = 1; frame <= frames; frame++) {
    world.step(dt);
    trace.push({ frame, x: box.getPosition().x, vx: box.getLinearVelocity().x });
  }

  return { world, mass: box.getMass(), trace };
}

describe("Buffer beam restitution threshold", function (): void {
  const cases: { name: string; speed: number; dt: number; frames: number; buffer: boolean; expected: [number, number, number][] }[] = [
    {
      name: "slow box bounces off buffer beam at dt = 1/60",
      speed: 0.4, dt: 1 / 60, frames: 80, buffer: true,
      expected: [
        [44, 0.2799999999999997, -0.4000000000000001],
        [80, 0.04000000000000002, -0.4000000000000001],
      ],
    },
    {
      name: "fast box bounces off buffer beam at dt = 1/60",
      speed: 3, dt: 1 / 60, frames: 40, buffer: true,
      expected: [
        [6, 0.2800390625000003, -3],
        [40, -1.419960937500000, -3],
      ],
    },
    {
      name: "slow box rests against normal beam at dt = 1/60",
      speed: 0.4, dt: 1 / 60, frames: 80, buffer: false,
      expected: [[80, 0.285000001634662, 0]],
    },
    {
      name: "slow box bounces off buffer beam at dt = 1/30",
      speed: 0.4, dt: 1 / 30, frames: 40, buffer: true,
      expected: [
        [23, 0.2799999999999999, -0.4000000000000001],
        [40, 0.05333333333333326, -0.4000000000000001],
      ],
    },
    {
      name: "slow box rests against normal beam at dt = 1/30",
      speed: 0.4, dt: 1 / 30, frames: 40, buffer: false,
      expected: [[40, 0.2850066023468763, 0]],
    },
    {
      name: "fast box bounces off buffer beam at dt = 1/30",
      speed: 3, dt: 1 / 30, frames: 3, buffer: true,
      expected: [[3, 0.2800390625000002, -3]],
    },
  ];

  for (const testCase of cases) {
    it(testCase.name, function (): void {
      const { mass, trace } = run(testCase.speed, testCase.dt, testCase.frames, testCase.buffer);

      expect(mass).closeTo(0.36, 1e-12);
      for (const [frame, x, vx] of testCase.expected) {
        const point = trace[frame - 1];
        expect(point.frame).equal(frame);
        expect(point.x).closeTo(x, 1e-9);
        expect(point.vx).closeTo(vx, 1e-9);
      }
    });
  }

  it("keeps the fast-box trace identical regardless of the buffer threshold", function (): void {
    const buffered = run(3, 1 / 60, 40, true).trace;
    const normal = run(3, 1 / 60, 40, false).trace;
    expect(buffered).to.deep.equal(normal);
  });

  it("uses the current Settings.velocityThreshold when no fixture threshold is given", function (): void {
    const savedThreshold = Settings.velocityThreshold;
    try {
      const world = new World();
      world.setGravity(new Vec2(0, 0));
      const beam = world.createBody({ type: Body.STATIC, position: new Vec2(0.8, 0) });
      const fixture = beam.createFixture(new BoxShape(0.2, 2), { friction: 0, restitution: 1 });
      expect(fixture.getRestitutionThreshold()).closeTo(1.0, 1e-12);

      // The example projects change the setting at runtime, so new fixtures
      // must pick up the new value instead of a module-load-time snapshot.
      Settings.velocityThreshold = 0;
      const world2 = new World();
      world2.setGravity(new Vec2(0, 0));
      const beam2 = world2.createBody({ type: Body.STATIC, position: new Vec2(0.8, 0) });
      const fixture2 = beam2.createFixture(new BoxShape(0.2, 2), { friction: 0, restitution: 1 });
      expect(fixture2.getRestitutionThreshold()).closeTo(0, 1e-12);

      const box = world2.createBody({
        type: Body.DYNAMIC,
        position: new Vec2(0, 0),
        fixedRotation: true,
        linearVelocity: new Vec2(0.4, 0),
      });
      box.createFixture(new BoxShape(0.3, 0.3), { density: 1, friction: 0, restitution: 1 });
      for (let frame = 0; frame < 80; frame++) world2.step(1 / 60);
      expect(box.getLinearVelocity().x).closeTo(-0.4000000000000001, 1e-9);
    } finally {
      Settings.velocityThreshold = savedThreshold;
    }
  });

  it("opens an older handoff without the threshold field using the default", function (): void {
    const fresh = run(0.4, 1 / 60, 0, false);
    const json = Serializer.toJson(fresh.world) as any[];

    // Simulate an archive written before the field existed.
    for (const entry of json) {
      if (entry && entry.restitutionThreshold !== undefined) {
        delete entry.restitutionThreshold;
      }
    }
    const validate = new Ajv().compile(schema);
    expect(validate(json)).to.equal(true);

    const restored = Serializer.fromJson(json);
    let beam = restored.getBodyList();
    while (beam && !beam.isStatic()) {
      beam = beam.getNext();
    }
    expect(beam).to.not.equal(null);
    expect(beam!.getFixtureList().getRestitutionThreshold()).closeTo(Settings.velocityThreshold, 1e-12);
  });

  it("survives a handoff written before stepping and passes the archive schema", function (): void {
    const handoffCases: { dt: number; frames: number; checkFrames: number[] }[] = [
      { dt: 1 / 60, frames: 80, checkFrames: [44, 80] },
      { dt: 1 / 30, frames: 40, checkFrames: [23, 40] },
    ];

    for (const { dt, frames, checkFrames } of handoffCases) {
      const original = run(0.4, dt, frames, true);

      // The handoff is written before any step is taken.
      const fresh = run(0.4, dt, 0, true);
      const json = Serializer.toJson(fresh.world);

      const validate = new Ajv().compile(schema);
      expect(validate(json)).to.equal(true);

      // The archive carries no notes on the beam or the box.
      for (const entry of json) {
        expect(entry).to.not.have.property("userData");
        expect(entry).to.not.have.property("appData");
      }

      const restored = Serializer.fromJson(json);
      // Re-serializing the opened handoff produces the same archive.
      expect(Serializer.toJson(restored)).to.deep.equal(json);

      let box = restored.getBodyList();
      while (box && !box.isDynamic()) {
        box = box.getNext();
      }
      expect(box).to.not.equal(null);
      expect(box!.getMass()).closeTo(0.36, 1e-12);

      const restoredTrace: TracePoint[] = [];
      for (let frame = 1; frame <= frames; frame++) {
        restored.step(dt);
        restoredTrace.push({ frame, x: box!.getPosition().x, vx: box!.getLinearVelocity().x });
      }

      // The handoff run coincides with the non-handoff run at every frame,
      // in particular at the checked frames.
      expect(restoredTrace).to.deep.equal(original.trace);
      for (const frame of checkFrames) {
        expect(restoredTrace[frame - 1]).to.deep.equal(original.trace[frame - 1]);
      }
    }
  });
});
