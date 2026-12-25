// 3D view of the field and robot, plain WebGL (no libraries, works offline). needs field_data.js (FIELD) and robot_mesh.js (ROBOT_MESH).
const PIN_COLORS = ["#f2ba2b", "#ff3d49", "#0087e0"];
function View3D(canvas) {
  const gl = canvas.getContext("webgl", { antialias: true, preserveDrawingBuffer: true });
  if (!gl) return null;
  const shader = (type, src) => { const s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s); return s; };
  const prog = gl.createProgram();
  gl.attachShader(prog, shader(gl.VERTEX_SHADER, `
    attribute vec3 pos, nor, col; attribute float lift;
    uniform mat4 vp; uniform vec3 off; uniform vec2 rot; uniform float dz, shadow;
    varying vec3 vc;
    void main() {
      vec3 p = vec3(off.x + pos.x * rot.x + pos.y * rot.y, off.y - pos.x * rot.y + pos.y * rot.x, pos.z + off.z + dz * lift);
      vec3 n = vec3(nor.x * rot.x + nor.y * rot.y, -nor.x * rot.y + nor.y * rot.x, nor.z);
      float d = abs(dot(n, normalize(vec3(-0.35, -0.5, 0.8))));   // key light, a weak fill from the other side, a little shine
      vc = col * (0.42 + 0.52 * d + 0.14 * abs(dot(n, normalize(vec3(0.8, 0.3, 0.3))))) + vec3(0.16 * pow(abs(dot(n, normalize(vec3(-0.25, -0.55, 0.8)))), 28.0));
      if (shadow > 0.5) { p = vec3(p.x + 0.44 * p.z, p.y + 0.62 * p.z, 0.03); vc = vec3(0.29, 0.295, 0.31); }
      gl_Position = vp * vec4(p, 1.0);
    }`));
  gl.attachShader(prog, shader(gl.FRAGMENT_SHADER, "precision mediump float; varying vec3 vc; void main() { gl_FragColor = vec4(vc, 1.0); }"));
  gl.linkProgram(prog);
  gl.useProgram(prog);
  const at = n => gl.getAttribLocation(prog, n), un = n => gl.getUniformLocation(prog, n);
  const A = { pos: at("pos"), nor: at("nor"), col: at("col"), lift: at("lift") }, U = { vp: un("vp"), off: un("off"), rot: un("rot"), dz: un("dz"), shadow: un("shadow") };
  for (const k in A) gl.enableVertexAttribArray(A[k]);
  gl.enable(gl.DEPTH_TEST);

  // a mesh is one buffer: x y z, normal, rgb, lift weight per vertex
  function mesh(tris, buffer) {   // tris: [p0, p1, p2, [r,g,b], w0, w1, w2]
    const data = new Float32Array(tris.length * 30);
    let o = 0;
    for (const [a, b, c, rgb, wa = 0, wb = 0, wc = 0] of tris) {
      const ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2], vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
      let nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
      const L = Math.hypot(nx, ny, nz) || 1;
      for (const [p, w] of [[a, wa], [b, wb], [c, wc]]) { data.set([p[0], p[1], p[2], nx / L, ny / L, nz / L, rgb[0] / 255, rgb[1] / 255, rgb[2] / 255, w], o); o += 10; }
    }
    const buf = buffer || gl.createBuffer();
    gl.bindBuffer(gl.ARRAY_BUFFER, buf);
    gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW);
    return { buf, n: tris.length * 3 };
  }
  const hex = c => [1, 3, 5].map(i => parseInt(c.slice(i, i + 2), 16));
  const quad = (out, a, b, c, d, rgb) => out.push([a, b, c, rgb], [a, c, d, rgb]);
  function prism(out, xy, z0, z1, rgb) {
    const n = xy.length / 2, p = (i, z) => [xy[(i % n) * 2], xy[(i % n) * 2 + 1], z];
    for (let i = 0; i < n; i++) quad(out, p(i, z0), p(i + 1, z0), p(i + 1, z1), p(i, z1), rgb);
    for (let i = 1; i < n - 1; i++) out.push([p(0, z1), p(i, z1), p(i + 1, z1), rgb]);
  }
  const box = (out, x0, x1, y0, y1, z0, z1, rgb) => prism(out, [x0, y0, x1, y0, x1, y1, x0, y1], z0, z1, rgb);

  // field: foam tiles, the perimeter, then every CAD part (pins and cups separately so they can be carried)
  const floor = [];
  for (let i = -24; i < 24; i++) for (let j = -24; j < 24; j++) {   // foam tiles: a faint grain, a seam every 8 cells
    const s = HALF / 24, base = (Math.floor(i / 8) + Math.floor(j / 8)) & 1 ? 113 : 119, v = base + ((i * 7 + j * 13 + i * j * 5) % 3 + 3) % 3 - 1;
    const gap = k => ((k % 8) + 8) % 8 === 0 ? 0.12 : 0, x0 = i * s + gap(i), y0 = j * s + gap(j), x1 = (i + 1) * s - gap(i + 1), y1 = (j + 1) * s - gap(j + 1);
    quad(floor, [x0, y0, 0], [x1, y0, 0], [x1, y1, 0], [x0, y1, 0], [v, v + 2, v + 7]);
  }
  box(floor, -HALF, HALF, -HALF, HALF, -0.9, -0.6, [70, 72, 76]);
  for (const s of [-1, 1]) {
    for (const [z0, z1] of [[0, 2.4], [10.4, 11.5]]) {
      box(floor, -HALF - 1.6, HALF + 1.6, s * HALF, s * (HALF + 1.6), z0, z1, [32, 33, 37]);
      box(floor, s * HALF, s * (HALF + 1.6), -HALF, HALF, z0, z1, [32, 33, 37]);
    }
    for (const t of [-1, 1]) for (const c of [HALF / 3, HALF * 0.999]) box(floor, t * c - 0.5, t * c + 0.5, s * HALF, s * (HALF + 1.2), 0, 11.5, [150, 154, 160]);
  }
  function loft(out, rings, rgb, capped) {   // a part from its cross-sections
    const p = (r, k) => [r[(k % 12) * 3], r[(k % 12) * 3 + 1], r[(k % 12) * 3 + 2]];
    for (let i = 1; i < rings.length; i++) for (let k = 0; k < 12; k++) quad(out, p(rings[i - 1], k), p(rings[i - 1], k + 1), p(rings[i], k + 1), p(rings[i], k), rgb);
    if (capped) for (const r of [rings[0], rings.at(-1)]) for (let k = 1; k < 11; k++) out.push([p(r, 0), p(r, k), p(r, k + 1), rgb]);
  }
  const pieces = [], solids = [];
  FIELD.forEach(([kind, color, z0, z1, xy, rings], i) => {
    const t = [];
    if (rings && rings.length > 1) loft(t, rings, hex(color), kind === "goal" || PIN_COLORS.includes(color));   // cups are open
    else prism(t, xy, z0, z1, hex(color));
    if (kind !== "piece") solids.push(...t);
    else {
      const n = xy.length / 2;
      pieces.push({ i, z0, x: xy.filter((_, k) => !(k & 1)).reduce((a, b) => a + b) / n, y: xy.filter((_, k) => k & 1).reduce((a, b) => a + b) / n, m: mesh(t) });
    }
  });
  const floorMesh = mesh(floor), solidMesh = mesh(solids);

  // the robot: drivetrain stays, the claw rides the lift, the four-bar links move more the nearer they are to the claw
  const robot = (typeof ROBOT_MESH === "undefined" ? [] : ROBOT_MESH).flatMap((g, group) => {
    const pos = new Int16Array(Uint8Array.from(atob(g.p), ch => ch.charCodeAt(0)).buffer), col = Uint8Array.from(atob(g.c), ch => ch.charCodeAt(0));
    const w = y => group === 2 ? 1 : group === 1 ? Math.max(0, Math.min(1, (y + 6) / 9.5)) : 0;
    const out = [];
    for (let t = 0; t < col.length / 3; t++) {
      const p = k => [pos[t * 9 + k * 3] / 100, pos[t * 9 + k * 3 + 1] / 100, pos[t * 9 + k * 3 + 2] / 100], a = p(0), b = p(1), c = p(2);
      out.push([a, b, c, [col[t * 3], col[t * 3 + 1], col[t * 3 + 2]], w(a[1]), w(b[1]), w(c[1])]);
    }
    return out;
  });
  const robotMesh = mesh(robot);
  const line = { buf: gl.createBuffer(), n: 0 };

  function put(m, off = [0, 0, 0], h = 0, dz = 0) {
    if (!m.n) return;
    gl.bindBuffer(gl.ARRAY_BUFFER, m.buf);
    gl.vertexAttribPointer(A.pos, 3, gl.FLOAT, false, 40, 0);
    gl.vertexAttribPointer(A.nor, 3, gl.FLOAT, false, 40, 12);
    gl.vertexAttribPointer(A.col, 3, gl.FLOAT, false, 40, 24);
    gl.vertexAttribPointer(A.lift, 1, gl.FLOAT, false, 40, 36);
    gl.uniform3fv(U.off, off);
    gl.uniform2f(U.rot, Math.cos(h * Math.PI / 180), Math.sin(h * Math.PI / 180));
    gl.uniform1f(U.dz, dz);
    gl.drawArrays(gl.TRIANGLES, 0, m.n);
  }

  const view = {
    yaw: 0, pitch: 0.75, dist: 175, follow: false, pieces,
    path(points) {   // [[x, y], ...]: a ribbon on the floor
      const t = [];
      for (let i = 1; i < points.length; i++) {
        const [ax, ay] = points[i - 1], [bx, by] = points[i], L = Math.hypot(bx - ax, by - ay);
        if (L < 0.1) continue;
        const nx = -(by - ay) / L * 0.45, ny = (bx - ax) / L * 0.45;
        quad(t, [ax + nx, ay + ny, 0.12], [bx + nx, by + ny, 0.12], [bx - nx, by - ny, 0.12], [ax - nx, ay - ny, 0.12], [242, 186, 43]);
      }
      line.n = mesh(t, line.buf).n;
    },
    // pose: {x, y, h} on the field. lift: inches above the CAD pose. moved: {piece index: [x, y, z]} shifts. extra: [[piece index, x, y, z]] copies
    draw(pose, lift, moved = {}, extra = []) {
      const w = canvas.clientWidth * devicePixelRatio | 0, h = canvas.clientHeight * devicePixelRatio | 0;
      if (canvas.width !== w || canvas.height !== h) canvas.width = w, canvas.height = h;
      gl.viewport(0, 0, w, h);
      gl.clearColor(0.078, 0.082, 0.094, 1);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      const target = view.follow ? [pose.x, pose.y, 5] : [0, 0, 0], d = view.follow ? view.dist * 0.4 : view.dist * Math.max(1, h / w);
      const cp = Math.cos(view.pitch), sp = Math.sin(view.pitch), cy = Math.cos(view.yaw), sy = Math.sin(view.yaw);
      const eye = [target[0] - sy * cp * d, target[1] - cy * cp * d, target[2] + sp * d];
      const f = [sy * cp, cy * cp, -sp], r = [cy, -sy, 0], u = [sy * sp, cy * sp, cp];
      const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
      const near = 2, far = 900, k = 1 / Math.tan(0.36);
      const V = [r[0], u[0], -f[0], 0, r[1], u[1], -f[1], 0, r[2], u[2], -f[2], 0, -dot(r, eye), -dot(u, eye), dot(f, eye), 1];
      const P = [k * h / w, 0, 0, 0, 0, k, 0, 0, 0, 0, (far + near) / (near - far), -1, 0, 0, 2 * far * near / (near - far), 0];
      const VP = new Float32Array(16);
      for (let c = 0; c < 4; c++) for (let row = 0; row < 4; row++) for (let i = 0; i < 4; i++) VP[c * 4 + row] += P[i * 4 + row] * V[c * 4 + i];
      gl.uniformMatrix4fv(U.vp, false, VP);
      const things = () => {
        put(solidMesh);
        for (const p of pieces) put(p.m, moved[p.i] || [0, 0, 0]);
        for (const [i, x, y, z] of extra) put(pieces.find(p => p.i === i).m, [x, y, z]);
        put(robotMesh, [pose.x, pose.y, 0], pose.h, lift);
      };
      put(floorMesh);
      gl.uniform1f(U.shadow, 1); things(); gl.uniform1f(U.shadow, 0);
      put(line);
      things();
    },
    sprite(size, half) {   // the robot seen straight down, for the 2D map: heading 0, `half` inches to each edge
      const c = document.createElement("canvas");
      canvas.width = canvas.height = size;
      gl.viewport(0, 0, size, size);
      gl.clearColor(0, 0, 0, 0);
      gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
      gl.uniformMatrix4fv(U.vp, false, new Float32Array([1 / half, 0, 0, 0, 0, 1 / half, 0, 0, 0, 0, -1 / 40, 0, 0, 0, 0, 1]));
      put(robotMesh);
      c.width = c.height = size;
      c.getContext("2d").drawImage(canvas, 0, 0);
      return c;
    },
  };
  return view;
}
