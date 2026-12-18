import type { ClimbSample } from '../core/climb';

export type Playing = 'up' | 'down' | null;

/** Gaps below this are drawn as a warning. */
const TIGHT = 0.01;

/** Playback buttons, scrubber, and a strip showing where in the climb there are problems. */
export class Timeline {
  onSeek: (t: number) => void = () => {};
  onPlay: (p: Playing) => void = () => {};

  private readonly up = document.createElement('button');
  private readonly down = document.createElement('button');
  private readonly slider = document.createElement('input');
  private readonly strip = document.createElement('canvas');
  private readonly label = document.createElement('output');
  private playing: Playing = null;

  constructor(container: Element) {
    this.up.onclick = () => this.onPlay(this.playing === 'up' ? null : 'up');
    this.down.onclick = () => this.onPlay(this.playing === 'down' ? null : 'down');
    Object.assign(this.slider, { type: 'range', min: '0', step: '0.001', value: '0' });
    this.slider.setAttribute('aria-label', 'Position in the climb');
    this.slider.oninput = () => this.onSeek(Number(this.slider.value));
    this.strip.height = 1;
    this.strip.title = 'Green: possible. Amber: under 10 mm of clearance. Red: impossible.';
    const track = document.createElement('div');
    track.className = 'track';
    track.append(this.slider, this.strip);
    container.append(this.up, this.down, track, this.label);
    this.setPlaying(null);
  }

  setPlaying(p: Playing) {
    this.playing = p;
    this.up.textContent = p === 'up' ? 'Pause' : 'Climb';
    this.down.textContent = p === 'down' ? 'Pause' : 'Descend';
  }

  setClimb(length: number, samples: ClimbSample[]) {
    this.slider.max = String(length);
    this.strip.width = samples.length;
    const ctx = this.strip.getContext('2d')!;
    samples.forEach((s, i) => {
      ctx.fillStyle = s.problems.length ? '#d6362b' : s.gap !== null && s.gap < TIGHT ? '#e0a020' : '#3a9d5d';
      ctx.fillRect(i, 0, 1, 1);
    });
  }

  setTime(t: number, endless = false) {
    this.slider.value = String(t);
    this.label.textContent = endless ? `Step ${t.toFixed(2)}, endless` : `Step ${t.toFixed(2)} of ${this.slider.max}`;
  }
}
