/**
 * A driver learned in MuJoCo (training/balance.py): it keeps the robot up on two wheels where it stands. It sees what the
 * robot senses (pass Senses through `Sensors`) and gives motor speeds, 120 times a second, exactly as the training did.
 */
import type { Commands, Driver, Senses } from './driver';
import type { RobotDesign } from './design';
import { legPoints, mountAngle, type RobotState } from './kinematics';
import { wrap } from './math';
import type { Plan } from './plan';

export interface Policy {
  mean: number[];
  std: number[];
  layers: { w: number[][]; b: number[] }[];
  activation: 'elu';
  /** What an action of 1 asks of each leg's yaw and elbow (beyond following its wheel), slide, steer and drive; of the hub's
   *  speed ahead and to the left and its turning; and of the lifted leg's yaw and elbow. */
  scale: number[];
  hubScale: number[];
  liftedArms: number;
  rate: number;
}

/** Where training balances: the pose at which the first two-wheel stretch of a plan has its lifted wheel highest. */
export function balancePose(d: RobotDesign, plan: Plan): { state: RobotState; lifted: number; pose: number } {
  const two = plan.poses.map((pose, i) => ({ pose, i })).filter(({ pose }) => pose.feet.filter((f) => f.planted).length === 2);
  let end = two[0].i;
  while (two.some(({ i }) => i === end + 1)) end++;
  const height = ({ pose }: (typeof two)[number]) => legPoints(d, pose.state, pose.feet.findIndex((f) => !f.planted)).axle[2];
  const best = two.filter(({ i }) => i <= end).reduce((a, b) => (height(b) > height(a) ? b : a));
  return { state: best.pose.state, lifted: best.pose.feet.findIndex((f) => !f.planted), pose: best.i };
}

/** The network: scale the observation, then each layer, with ELU between them. */
export function run(p: Policy, input: number[]): number[] {
  let x = input.map((v, i) => (v - p.mean[i]) / p.std[i]);
  p.layers.forEach(({ w, b }, k) => {
    x = w.map((row, i) => row.reduce((sum, v, j) => sum + v * x[j], b[i]));
    if (k < p.layers.length - 1) x = x.map((v) => (v > 0 ? v : Math.expm1(v)));
  });
  return x;
}

const heading = (yaw: number, [x, y]: number[]) => [Math.cos(yaw) * x + Math.sin(yaw) * y, -Math.sin(yaw) * x + Math.cos(yaw) * y];

/**
 * Motor speeds from the policy's actions. A standing leg's arms move as they must for its wheel to roll as asked while the hub
 * moves as asked, so that wheels and arms don't fight; the policy adds a little to that. As training/dervish/balance.py's commands().
 */
export function follow(d: RobotDesign, p: Policy, legs: RobotState['legs'], lifted: number, a: number[]): Commands {
  const [ahead, left, turn] = p.hubScale.map((s, i) => a[15 + i] * s);
  return legs.map((j, k) => {
    const [yaw, elbow, slide, steer, drive] = p.scale.map((s, i) => a[5 * k + i] * (k === lifted && i < 2 ? p.liftedArms : s));
    const m = mountAngle(d, k), A = m + j.yaw, O = A + j.elbow, roll = O + j.steer;
    const px = d.hipRadius * Math.cos(m) + d.thigh * Math.cos(A) + d.forearm * Math.cos(O);
    const py = d.hipRadius * Math.sin(m) + d.thigh * Math.sin(A) + d.forearm * Math.sin(O);
    const vx = drive * Math.cos(roll) - ahead + turn * py, vy = drive * Math.sin(roll) - left - turn * px;
    const [j11, j12] = [-d.thigh * Math.sin(A) - d.forearm * Math.sin(O), -d.forearm * Math.sin(O)];
    const [j21, j22] = [d.thigh * Math.cos(A) + d.forearm * Math.cos(O), d.forearm * Math.cos(O)];
    let det = j11 * j22 - j12 * j21;
    if (Math.abs(det) < 1e-3) det = 1e-3;
    const standing = k !== lifted;
    return {
      yaw: yaw + (standing ? (j22 * vx - j12 * vy) / det : 0), elbow: elbow + (standing ? (-j21 * vx + j11 * vy) / det : 0),
      slide, steer, drive, load: false, effort: { yaw: 0, elbow: 0, slide: 0, drive: 0 },
    };
  });
}

export class LearnedBalancer implements Driver {
  private history: number[][] = [new Array(7).fill(0), new Array(7).fill(0)];
  private actions = new Array(18).fill(0);
  doing = 'Balancing';

  /** `pose`: the joints it was trained to hold, with leg `lifted` in the air. */
  constructor(private readonly design: RobotDesign, private readonly policy: Policy, private readonly pose: RobotState, private readonly lifted: number) {}

  /** What the policy sees, in the order training/dervish/balance.py gives it. */
  observe(s: Senses): number[] {
    const { pitch, roll, yaw } = s.body;
    const body = [pitch, roll, ...heading(yaw, s.tipping), ...heading(yaw, s.velocity), s.velocity[2]];
    const off = s.legs.flatMap((j, k) => {
      const p = this.pose.legs[k];
      return [j.yaw - p.yaw, j.elbow - p.elbow, j.slide - p.slide, wrap(j.steer - p.steer)];
    });
    const out = [...body, ...this.history.flat(), ...off, ...s.touching.map(Number), ...this.actions];
    this.history = [body, this.history[0]];
    return out;
  }

  act(senses: Senses): Commands {
    const a = run(this.policy, this.observe(senses)).map((v) => Math.max(-3, Math.min(3, v)));
    this.actions = a;
    return follow(this.design, this.policy, senses.legs, this.lifted, a);
  }
}
