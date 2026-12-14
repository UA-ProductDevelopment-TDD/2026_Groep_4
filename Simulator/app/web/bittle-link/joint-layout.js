// Joint sliders laid out like Petoi's Skill Composer, seen as the crab: arm on top, a top view of the crab in the
// middle (eyes = front at the top, claw on the right) and each leg's sliders at its own corner (knee outside, shoulder
// inside). Crab legs = dog legs turned a quarter: front right = Bittle's left front (8, 12), front left = left back
// (11, 15), back right = right front (9, 13), back left = right back (10, 14). Used by the robot console (servo degrees) and by
// Studio's pose inspector (simulation joint degrees). Positions are keyed by OpenCat servo index.
//   controls: [{servo, title, min, max, step, value, sliderId, numberId, mirrored, onInput(value), onCommit(value)}]
//   mirrored: a horizontal slider whose largest angle is on the left, for a joint that turns left as its angle grows.

export const LEGS = [['Front left', 'lf', [15, 11]], ['Front right', 'rf', [8, 12]], ['Back left', 'lb', [14, 10]], ['Back right', 'rb', [9, 13]]];
// Crab names of Bittle's legs (joint names in the model stay Bittle's: left-front-shoulder-joint ...).
export const CRAB_LEG = {'left-front': 'front right', 'left-back': 'front left', 'right-front': 'back right', 'right-back': 'back left'};
export function crabLabel(name) {
  for (const [dog, crab] of Object.entries(CRAB_LEG)) if (name.startsWith(dog)) return crab + name.slice(dog.length).replace(/-joint$/, '').replaceAll('-', ' ');
  return name.replace(/-joint$/, '').replaceAll('-', ' ').replaceAll('_', ' ');
}
const LEFT_SERVOS = new Set([8, 12, 11, 15]);
// Crab top view (150 x 120): eyes at the top, claw (arm swing, servo 0) on the right; knees outside the shoulders.
const DIAGRAM = {0: [134, 60], 8: [98, 38], 12: [98, 18], 9: [98, 82], 13: [98, 102], 11: [52, 38], 15: [52, 18], 10: [52, 82], 14: [52, 102]};

// Default OpenCat servo index for a Bittle joint name; -1 if it is not one of Bittle's joints.
export function bittleServo(name) {
  if (/neck|head/.test(name)) return 0;
  if (/elbow/.test(name)) return 3;   // crab claw elbow (arm v5: servo slot 3, Petoi lets it turn -120..120)
  if (/pincer/.test(name)) return 2;  // crab pincer servo (claw v5)
  for (const [leg, index] of [['left-front', 8], ['right-front', 9], ['right-back', 10], ['left-back', 11]])
    if (name.includes(leg)) return /knee/.test(name) ? index + 4 : /shoulder/.test(name) ? index : -1;
  return -1;
}

export function renderJointLayout(container, controls) {
  const byServo = new Map(controls.map(control => [control.servo, control]));
  const wrapper = document.createElement('div'); wrapper.className = 'joint-layout';
  const grid = document.createElement('div'); grid.className = 'joint-sliders';
  const highlight = (servo, on) => wrapper.querySelectorAll(`[data-servo="${servo}"]`).forEach(el => el.classList.toggle('active', on));

  function control(spec, vertical) {
    // Left legs' sliders run top-to-bottom so both sides of the body feel mirrored, as the legs themselves are.
    const box = document.createElement('div'); box.className = `joint-control${vertical ? ' vertical' : ''}${vertical && LEFT_SERVOS.has(spec.servo) ? ' inverted' : ''}${!vertical && spec.mirrored ? ' mirrored' : ''}`; box.dataset.servo = spec.servo;
    const head = document.createElement('div'); head.className = 'joint-label';
    head.append(Object.assign(document.createElement('b'), {textContent: `(${spec.servo})`}), ` ${spec.title}`);
    const attrs = {min: spec.min, max: spec.max, step: spec.step ?? 1, value: spec.value};
    const slider = Object.assign(document.createElement('input'), {type: 'range', ...attrs});
    const number = Object.assign(document.createElement('input'), {type: 'number', ...attrs});
    if (spec.sliderId) slider.id = spec.sliderId;
    if (spec.numberId) number.id = spec.numberId;
    slider.setAttribute('aria-label', `${spec.label || spec.title} (servo ${spec.servo}) angle`);
    number.setAttribute('aria-label', `${spec.label || spec.title} (servo ${spec.servo}) degrees`);
    slider.oninput = () => spec.onInput?.(slider.value, slider, number);
    slider.onchange = () => spec.onCommit?.(slider.value, slider, number);
    number.onchange = () => spec.onCommit?.(number.value, slider, number);
    for (const el of [box, slider, number]) {
      el.addEventListener(el === box ? 'pointerenter' : 'focus', () => highlight(spec.servo, true));
      el.addEventListener(el === box ? 'pointerleave' : 'blur', () => highlight(spec.servo, false));
    }
    const limits = document.createElement('div'); limits.className = 'joint-range';
    if (vertical) limits.textContent = `${Math.round(spec.min)}…${Math.round(spec.max)}°`;
    else {
      const ends = [`${Math.round(spec.min)}°`, `${Math.round(spec.max)}°`];
      if (spec.mirrored) ends.reverse();
      limits.append(...ends.map(text => Object.assign(document.createElement('span'), {textContent: text})));
    }
    box.append(head, slider, limits, number);
    return box;
  }

  function diagram() {
    const ns = 'http://www.w3.org/2000/svg', svg = document.createElementNS(ns, 'svg');
    svg.setAttribute('viewBox', '0 0 150 120'); svg.setAttribute('class', 'joint-diagram'); svg.setAttribute('role', 'img');
    svg.setAttribute('aria-label', 'The crab seen from above, eyes (front) at the top, claw on the right, with servo numbers');
    const add = (parent, tag, attrs, text) => { const node = document.createElementNS(ns, tag); Object.entries(attrs).forEach(([k, v]) => node.setAttribute(k, v)); if (text !== undefined) node.textContent = text; parent.append(node); return node; };
    add(svg, 'rect', {x: 30, y: 30, width: 90, height: 60, rx: 10, class: 'body'});
    add(svg, 'path', {d: 'M120 50 L140 44 L148 52 L140 58 L146 66 L138 74 L120 70 Z', class: 'head'});          // claw
    for (const x of [68, 82]) add(svg, 'ellipse', {cx: x, cy: 30, rx: 4, ry: 5, class: 'head'});                    // eyes
    add(svg, 'text', {x: 75, y: 58, class: 'caption'}, 'CRAB'); add(svg, 'text', {x: 75, y: 68, class: 'caption small'}, 'top view');
    add(svg, 'text', {x: 75, y: 9, class: 'side'}, 'front'); add(svg, 'text', {x: 75, y: 118, class: 'side'}, 'back');
    for (const [servo, [x, y]] of Object.entries(DIAGRAM)) {
      const spec = byServo.get(Number(servo));
      if (!spec) continue;
      const dot = add(svg, 'g', {class: 'servo-dot', 'data-servo': servo, tabindex: 0, role: 'button', 'aria-label': `${spec.label || spec.title}, servo ${servo}`});
      add(dot, 'title', {}, `${spec.label || spec.title} · servo ${servo}`);
      add(dot, 'circle', {cx: x, cy: y, r: 9});
      add(dot, 'text', {x, y: y + 3.5}, servo);
      const focus = () => wrapper.querySelector(`.joint-control[data-servo="${servo}"] input[type=range]`)?.focus();
      dot.addEventListener('click', focus);
      dot.addEventListener('keydown', event => { if (event.key === 'Enter' || event.key === ' ') { event.preventDefault(); focus(); } });
      dot.addEventListener('pointerenter', () => highlight(servo, true)); dot.addEventListener('pointerleave', () => highlight(servo, false));
    }
    return svg;
  }

  const parts = [];
  if (byServo.has(0)) {
    const head = control(byServo.get(0), false);
    const claw = [1, 3, 2].filter(servo => byServo.has(servo)).map(servo => control(byServo.get(servo), false));
    if (claw.length) {   // crab: claw elbow and pincer sit next to the arm swing (servo 0)
      const group = document.createElement('div'); group.className = 'joint-claw area-head';
      group.append(head, ...claw); parts.push(group);
    } else { head.classList.add('area-head'); parts.push(head); }
  }
  const centre = document.createElement('div'); centre.className = 'joint-centre area-body'; centre.append(diagram()); parts.push(centre);
  for (const [title, area, servos] of LEGS) {
    const specs = servos.map(servo => byServo.get(servo)).filter(Boolean);
    if (!specs.length) continue;
    const group = document.createElement('div'); group.className = `joint-leg area-${area}`;
    group.append(Object.assign(document.createElement('div'), {className: 'joint-leg-title', textContent: title}));
    const sliders = document.createElement('div'); sliders.className = 'joint-leg-sliders';
    sliders.append(...specs.map(spec => control(spec, true)));
    group.append(sliders); parts.push(group);
  }
  grid.append(...parts); wrapper.append(grid); container.replaceChildren(wrapper);
  return wrapper;
}
