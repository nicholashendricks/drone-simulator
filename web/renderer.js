const shaderCode = `
struct Uniforms {
  view_projection: mat4x4<f32>,
}
@group(0) @binding(0) var<uniform> uniforms: Uniforms;

struct VertexInput {
  @location(0) position: vec3<f32>,
  @location(1) color: vec4<f32>,
}
struct VertexOutput {
  @builtin(position) position: vec4<f32>,
  @location(0) color: vec4<f32>,
}

@vertex
fn vertex_main(input: VertexInput) -> VertexOutput {
  var output: VertexOutput;
  output.position = uniforms.view_projection * vec4<f32>(input.position, 1.0);
  output.color = input.color;
  return output;
}

@fragment
fn fragment_main(input: VertexOutput) -> @location(0) vec4<f32> {
  return input.color;
}
`;

export class DroneRenderer {
  constructor(canvas) {
    this.canvas = canvas;
    this.context = canvas.getContext("webgpu");
    this.device = null;
    this.pipeline = null;
    this.vertexBuffer = null;
    this.uniformBuffer = null;
    this.depthTexture = null;
    this.format = null;
    this.cameraAzimuth = -0.85;
    this.cameraElevation = 0.48;
    this.cameraDistance = 21;
    this.drag = null;
    this.firstPerson = false;
  }

  setFirstPerson(enabled) {
    this.firstPerson = enabled;
  }

  async initialize() {
    if (!navigator.gpu || !this.context) {
      throw new Error("This browser does not expose WebGPU. Use a WebGPU-enabled desktop browser.");
    }

    const adapter = await navigator.gpu.requestAdapter();
    if (!adapter) {
      throw new Error("WebGPU could not find a compatible graphics adapter.");
    }
    this.device = await adapter.requestDevice();
    this.format = navigator.gpu.getPreferredCanvasFormat();
    this.context.configure({
      device: this.device,
      format: this.format,
      alphaMode: "opaque",
    });

    this.vertexBuffer = this.device.createBuffer({
      size: 8192 * 7 * Float32Array.BYTES_PER_ELEMENT,
      usage: GPUBufferUsage.VERTEX | GPUBufferUsage.COPY_DST,
    });
    this.uniformBuffer = this.device.createBuffer({
      size: 16 * Float32Array.BYTES_PER_ELEMENT,
      usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST,
    });

    const shader = this.device.createShaderModule({ code: shaderCode });
    this.pipeline = this.device.createRenderPipeline({
      layout: "auto",
      vertex: {
        module: shader,
        entryPoint: "vertex_main",
        buffers: [{
          arrayStride: 7 * Float32Array.BYTES_PER_ELEMENT,
          attributes: [
            { shaderLocation: 0, offset: 0, format: "float32x3" },
            { shaderLocation: 1, offset: 3 * Float32Array.BYTES_PER_ELEMENT, format: "float32x4" },
          ],
        }],
      },
      fragment: {
        module: shader,
        entryPoint: "fragment_main",
        targets: [{ format: this.format }],
      },
      primitive: { topology: "line-list" },
      depthStencil: {
        format: "depth24plus",
        depthWriteEnabled: true,
        depthCompare: "less",
      },
    });
    this.bindGroup = this.device.createBindGroup({
      layout: this.pipeline.getBindGroupLayout(0),
      entries: [{ binding: 0, resource: { buffer: this.uniformBuffer } }],
    });

    this.bindCameraControls();
    this.resize();
  }

  bindCameraControls() {
    this.canvas.addEventListener("pointerdown", (event) => {
      this.drag = { x: event.clientX, y: event.clientY, id: event.pointerId };
      this.canvas.setPointerCapture(event.pointerId);
    });
    this.canvas.addEventListener("pointermove", (event) => {
      if (!this.drag || this.drag.id !== event.pointerId) return;
      this.cameraAzimuth -= (event.clientX - this.drag.x) * 0.008;
      this.cameraElevation = Math.max(
        0.12,
        Math.min(1.25, this.cameraElevation + (event.clientY - this.drag.y) * 0.006),
      );
      this.drag.x = event.clientX;
      this.drag.y = event.clientY;
    });
    this.canvas.addEventListener("pointerup", () => { this.drag = null; });
    this.canvas.addEventListener("pointercancel", () => { this.drag = null; });
    this.canvas.addEventListener("wheel", (event) => {
      event.preventDefault();
      this.cameraDistance = Math.max(7, Math.min(32, this.cameraDistance + event.deltaY * 0.012));
    }, { passive: false });
  }

  resize() {
    if (!this.device) return;
    const pixelRatio = Math.min(window.devicePixelRatio || 1, 2);
    const width = Math.max(1, Math.floor(this.canvas.clientWidth * pixelRatio));
    const height = Math.max(1, Math.floor(this.canvas.clientHeight * pixelRatio));
    if (this.canvas.width === width && this.canvas.height === height && this.depthTexture) return;
    this.canvas.width = width;
    this.canvas.height = height;
    this.depthTexture?.destroy();
    this.depthTexture = this.device.createTexture({
      size: [width, height],
      format: "depth24plus",
      usage: GPUTextureUsage.RENDER_ATTACHMENT,
    });
  }

  render(memory, pointer, vertexCount, cameraPose) {
    if (!this.device || vertexCount === 0) return;
    this.resize();
    const vertices = new Float32Array(memory.buffer, pointer, vertexCount * 7);
    this.device.queue.writeBuffer(this.vertexBuffer, 0, vertices);
    this.device.queue.writeBuffer(
      this.uniformBuffer,
      0,
      makeViewProjection(
        this.canvas.width / this.canvas.height,
        this.cameraAzimuth,
        this.cameraElevation,
        this.cameraDistance,
        this.firstPerson ? cameraPose : null,
      ),
    );

    const encoder = this.device.createCommandEncoder();
    const pass = encoder.beginRenderPass({
      colorAttachments: [{
        view: this.context.getCurrentTexture().createView(),
        clearValue: { r: 0.055, g: 0.083, b: 0.11, a: 1 },
        loadOp: "clear",
        storeOp: "store",
      }],
      depthStencilAttachment: {
        view: this.depthTexture.createView(),
        depthClearValue: 1,
        depthLoadOp: "clear",
        depthStoreOp: "store",
      },
    });
    pass.setPipeline(this.pipeline);
    pass.setBindGroup(0, this.bindGroup);
    pass.setVertexBuffer(0, this.vertexBuffer);
    pass.draw(vertexCount);
    pass.end();
    this.device.queue.submit([encoder.finish()]);
  }
}

function makeViewProjection(aspect, azimuth, elevation, distance, cameraPose) {
  if (cameraPose) {
    const forward = rotateVector([1, 0, 0], cameraPose.attitude);
    const up = rotateVector([0, 0, 1], cameraPose.attitude);
    const offset = rotateVector([0.18, 0, 0.04], cameraPose.attitude);
    const eye = [
      cameraPose.position[0] + offset[0],
      cameraPose.position[1] + offset[1],
      cameraPose.position[2] + offset[2],
    ];
    const target = [
      eye[0] + forward[0] * 20,
      eye[1] + forward[1] * 20,
      eye[2] + forward[2] * 20,
    ];
    return multiply(
      perspective(Math.PI / 3, aspect, 0.035, 120),
      lookAt(eye, target, up),
    );
  }

  const target = [5, 0.5, 1.2];
  const horizontal = Math.cos(elevation) * distance;
  const eye = [
    target[0] + Math.cos(azimuth) * horizontal,
    target[1] + Math.sin(azimuth) * horizontal,
    target[2] + Math.sin(elevation) * distance,
  ];
  const view = lookAt(eye, target, [0, 0, 1]);
  const projection = perspective(Math.PI / 3, aspect, 0.1, 100);
  return multiply(projection, view);
}

function rotateVector(vector, attitude) {
  const [sinX, cosX] = [Math.sin(attitude[0]), Math.cos(attitude[0])];
  const [sinY, cosY] = [Math.sin(attitude[1]), Math.cos(attitude[1])];
  const [sinZ, cosZ] = [Math.sin(attitude[2]), Math.cos(attitude[2])];
  const xRotated = [
    vector[0],
    vector[1] * cosX - vector[2] * sinX,
    vector[1] * sinX + vector[2] * cosX,
  ];
  const yRotated = [
    xRotated[0] * cosY + xRotated[2] * sinY,
    xRotated[1],
    -xRotated[0] * sinY + xRotated[2] * cosY,
  ];
  return [
    yRotated[0] * cosZ - yRotated[1] * sinZ,
    yRotated[0] * sinZ + yRotated[1] * cosZ,
    yRotated[2],
  ];
}

function lookAt(eye, target, up) {
  const z = normalize(subtract(eye, target));
  const x = normalize(cross(up, z));
  const y = cross(z, x);
  return new Float32Array([
    x[0], y[0], z[0], 0,
    x[1], y[1], z[1], 0,
    x[2], y[2], z[2], 0,
    -dot(x, eye), -dot(y, eye), -dot(z, eye), 1,
  ]);
}

function perspective(fov, aspect, near, far) {
  const f = 1 / Math.tan(fov / 2);
  return new Float32Array([
    f / aspect, 0, 0, 0,
    0, f, 0, 0,
    0, 0, far / (near - far), -1,
    0, 0, (far * near) / (near - far), 0,
  ]);
}

function multiply(a, b) {
  const result = new Float32Array(16);
  for (let column = 0; column < 4; column += 1) {
    for (let row = 0; row < 4; row += 1) {
      result[column * 4 + row] =
        a[row] * b[column * 4]
        + a[4 + row] * b[column * 4 + 1]
        + a[8 + row] * b[column * 4 + 2]
        + a[12 + row] * b[column * 4 + 3];
    }
  }
  return result;
}

function subtract(a, b) {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

function dot(a, b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

function cross(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

function normalize(value) {
  const length = Math.hypot(value[0], value[1], value[2]) || 1;
  return [value[0] / length, value[1] / length, value[2] / length];
}
