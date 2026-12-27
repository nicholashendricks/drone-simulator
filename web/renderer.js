const shaderCode = `
struct Uniforms {
  view_projection: mat4x4<f32>,
  model: mat4x4<f32>,
  base_color: vec4<f32>,
  emissive_color: vec4<f32>,
  light_direction_intensity: vec4<f32>,
  light_color_enabled: vec4<f32>,
  spot_position_intensity: vec4<f32>,
  spot_direction_outer_cos: vec4<f32>,
  spot_color_inner_cos: vec4<f32>,
}
@group(0) @binding(0) var<uniform> uniforms: Uniforms;
@group(0) @binding(1) var base_texture: texture_2d<f32>;
@group(0) @binding(2) var base_sampler: sampler;

struct VertexInput {
  @location(0) position: vec3<f32>,
  @location(1) normal: vec3<f32>,
  @location(2) uv: vec2<f32>,
}
struct VertexOutput {
  @builtin(position) position: vec4<f32>,
  @location(0) normal: vec3<f32>,
  @location(1) uv: vec2<f32>,
  @location(2) world_position: vec3<f32>,
}

@vertex
fn vertex_main(input: VertexInput) -> VertexOutput {
  var output: VertexOutput;
  let world_position = uniforms.model * vec4<f32>(input.position, 1.0);
  output.position = uniforms.view_projection * world_position;
  output.normal = normalize((uniforms.model * vec4<f32>(input.normal, 0.0)).xyz);
  output.uv = input.uv;
  output.world_position = world_position.xyz;
  return output;
}

@fragment
fn fragment_main(input: VertexOutput) -> @location(0) vec4<f32> {
  let normal = normalize(input.normal);
  let directional_diffuse = max(dot(normal, normalize(uniforms.light_direction_intensity.xyz)), 0.0);
  let directional = 2.0 * directional_diffuse * uniforms.light_direction_intensity.w * uniforms.light_color_enabled.w;
  let spot_delta = input.world_position - uniforms.spot_position_intensity.xyz;
  let spot_distance_squared = max(dot(spot_delta, spot_delta), 0.01);
  let spot_surface_direction = spot_delta * inverseSqrt(spot_distance_squared);
  let spot_cone_cos = dot(normalize(uniforms.spot_direction_outer_cos.xyz), spot_surface_direction);
  let spot_cone = smoothstep(
    uniforms.spot_direction_outer_cos.w,
    uniforms.spot_color_inner_cos.w,
    spot_cone_cos,
  );
  let spot_surface_to_light = -spot_surface_direction;
  let spot_diffuse = max(dot(normal, spot_surface_to_light), 0.0);
  let spot_attenuation = 1.0 / (1.0 + 0.035 * spot_distance_squared);
  let spotlight = 2.0 * spot_diffuse * spot_cone * spot_attenuation
    * uniforms.spot_position_intensity.w;
  let lighting = vec3<f32>(0.24)
    + uniforms.light_color_enabled.rgb * directional
    + uniforms.spot_color_inner_cos.rgb * spotlight;
  let texel = textureSample(base_texture, base_sampler, input.uv);
  let linear_color = texel.rgb * uniforms.base_color.rgb * lighting + uniforms.emissive_color.rgb;
  let tone_mapped = linear_color / (vec3<f32>(1.0) + linear_color);
  let display_color = pow(max(tone_mapped, vec3<f32>(0.0)), vec3<f32>(0.454545));
  return vec4<f32>(display_color, texel.a * uniforms.base_color.a);
}
`;

const lineShaderCode = `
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

const skyShaderCode = `
struct SkyOutput {
  @builtin(position) position: vec4<f32>,
  @location(0) height: f32,
  @location(1) screen_coordinate: vec2<f32>,
}
@vertex
fn sky_vertex(@builtin(vertex_index) index: u32) -> SkyOutput {
  var positions = array<vec2<f32>, 3>(
    vec2<f32>(-1.0, -1.0),
    vec2<f32>(3.0, -1.0),
    vec2<f32>(-1.0, 3.0)
  );
  var output: SkyOutput;
  let point = positions[index];
  output.position = vec4<f32>(point, 1.0, 1.0);
  output.height = point.y * 0.5 + 0.5;
  output.screen_coordinate = point;
  return output;
}

fn cloud_hash(position: vec2<f32>) -> f32 {
  return fract(sin(dot(position, vec2<f32>(127.1, 311.7))) * 43758.5453);
}

fn cloud_noise(position: vec2<f32>) -> f32 {
  let cell = floor(position);
  let local = fract(position);
  let blend = local * local * (vec2<f32>(3.0) - 2.0 * local);
  let lower = mix(cloud_hash(cell), cloud_hash(cell + vec2<f32>(1.0, 0.0)), blend.x);
  let upper = mix(cloud_hash(cell + vec2<f32>(0.0, 1.0)), cloud_hash(cell + vec2<f32>(1.0, 1.0)), blend.x);
  return mix(lower, upper, blend.y);
}

@fragment
fn sky_fragment(input: SkyOutput) -> @location(0) vec4<f32> {
  let horizon = vec3<f32>(0.53, 0.70, 0.80);
  let zenith = vec3<f32>(0.08, 0.24, 0.43);
  let blend = smoothstep(0.0, 1.0, input.height);
  let sky = mix(horizon, zenith, blend);
  let cloud_coordinate = input.screen_coordinate * vec2<f32>(2.8, 1.45);
  let mass = cloud_noise(cloud_coordinate + vec2<f32>(4.6, 1.9));
  let detail = cloud_noise(cloud_coordinate * 2.1 + vec2<f32>(11.7, 6.3));
  let density = mass * 0.76 + detail * 0.24;
  let coverage = smoothstep(0.48, 0.62, density);
  let cloud_height = smoothstep(-0.2, 0.35, input.screen_coordinate.y);
  let cloud_alpha = coverage * cloud_height * 0.82;
  let cloud_color = mix(
    vec3<f32>(0.70, 0.77, 0.82),
    vec3<f32>(0.99, 0.99, 0.97),
    detail,
  );
  return vec4<f32>(mix(sky, cloud_color, cloud_alpha), 1.0);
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
    this.lineBindGroup = null;
    this.depthTexture = null;
    this.format = null;
    this.skyPipeline = null;
    this.meshes = [];
    this.activeScenario = "hill-course";
    this.activeVehicleRole = "drone";
    this.sampler = null;
    this.quadcopterCameraLocal = identityMat4();
    this.trackedCameraLocal = identityMat4();
    this.activeVehicleCameraLocal = this.quadcopterCameraLocal;
    this.cameraAzimuth = -0.85;
    this.cameraElevation = 0.48;
    this.cameraDistance = 21;
    this.drag = null;
    this.activePointers = new Map();
    this.pinchDistance = null;
    this.firstPerson = false;
    this.setDirectionalLight({
      enabled: true,
      azimuth: 45,
      elevation: 35,
      intensity: 1,
      temperature: 5500,
    });
    this.setDroneSpotlight({ enabled: true, intensity: 3, beamAngle: 65 });
    this.bindCameraControls();
  }

  setFirstPerson(enabled) {
    this.firstPerson = enabled;
  }

  setScenario(scenario) {
    this.activeScenario = scenario === "wind-tunnel" ? "wind-tunnel" : "hill-course";
    this.resetCamera();
  }

  setVehicleType(vehicleType) {
    this.activeVehicleRole = vehicleType === "tracked" ? "tracked" : "drone";
    this.activeVehicleCameraLocal = this.activeVehicleRole === "tracked"
      ? this.trackedCameraLocal
      : this.quadcopterCameraLocal;
    this.cameraDistance = this.activeVehicleRole === "tracked" ? 12 : 21;
  }

  zoomBy(factor) {
    if (!Number.isFinite(factor) || factor <= 0) return;
    this.cameraDistance = Math.max(3.5, Math.min(45, this.cameraDistance * factor));
  }

  resetCamera() {
    this.cameraAzimuth = -0.85;
    this.cameraElevation = 0.48;
    this.cameraDistance = this.activeScenario === "wind-tunnel" ? 12 : 21;
  }

  setDirectionalLight({ enabled, azimuth, elevation, intensity, temperature }) {
    const azimuthRadians = azimuth * Math.PI / 180;
    const elevationRadians = elevation * Math.PI / 180;
    const horizontal = Math.cos(elevationRadians);
    this.directionalLightDirection = [
      horizontal * Math.cos(azimuthRadians),
      horizontal * Math.sin(azimuthRadians),
      Math.sin(elevationRadians),
    ];
    this.directionalLightIntensity = intensity;
    this.directionalLightColor = colorTemperatureToRgb(temperature);
    this.directionalLightEnabled = enabled;
  }

  setDroneSpotlight({ enabled, intensity, beamAngle }) {
    this.droneSpotlightEnabled = enabled;
    this.droneSpotlightIntensity = enabled ? intensity : 0;
    this.droneSpotlightBeamAngle = beamAngle;
    const outerHalfAngle = beamAngle * Math.PI / 360;
    const innerHalfAngle = outerHalfAngle * 0.72;
    this.droneSpotlightOuterCos = Math.cos(outerHalfAngle);
    this.droneSpotlightInnerCos = Math.cos(innerHalfAngle);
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
    this.sampler = this.device.createSampler({
      magFilter: "linear",
      minFilter: "linear",
      mipmapFilter: "linear",
      addressModeU: "repeat",
      addressModeV: "repeat",
    });

    const shader = this.device.createShaderModule({ code: shaderCode });
    this.pipeline = this.device.createRenderPipeline({
      layout: "auto",
      vertex: {
        module: shader,
        entryPoint: "vertex_main",
        buffers: [{
          arrayStride: 8 * Float32Array.BYTES_PER_ELEMENT,
          attributes: [
            { shaderLocation: 0, offset: 0, format: "float32x3" },
            { shaderLocation: 1, offset: 3 * Float32Array.BYTES_PER_ELEMENT, format: "float32x3" },
            { shaderLocation: 2, offset: 6 * Float32Array.BYTES_PER_ELEMENT, format: "float32x2" },
          ],
        }],
      },
      fragment: {
        module: shader,
        entryPoint: "fragment_main",
        targets: [{ format: this.format }],
      },
      primitive: { topology: "triangle-list", cullMode: "back" },
      depthStencil: {
        format: "depth24plus",
        depthWriteEnabled: true,
        depthCompare: "less",
      },
    });

    const skyShader = this.device.createShaderModule({ code: skyShaderCode });
    this.skyPipeline = this.device.createRenderPipeline({
      layout: "auto",
      vertex: { module: skyShader, entryPoint: "sky_vertex" },
      fragment: {
        module: skyShader,
        entryPoint: "sky_fragment",
        targets: [{ format: this.format }],
      },
      primitive: { topology: "triangle-list" },
    });

    const lineShader = this.device.createShaderModule({ code: lineShaderCode });
    this.linePipeline = this.device.createRenderPipeline({
      layout: "auto",
      vertex: {
        module: lineShader,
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
        module: lineShader,
        entryPoint: "fragment_main",
        targets: [{ format: this.format }],
      },
      primitive: { topology: "line-list" },
      depthStencil: {
        format: "depth24plus",
        depthWriteEnabled: true,
        depthCompare: "less-equal",
      },
    });
    this.lineBindGroup = this.device.createBindGroup({
      layout: this.linePipeline.getBindGroupLayout(0),
      entries: [{ binding: 0, resource: { buffer: this.uniformBuffer } }],
    });

    this.resize();
  }

  async loadGltf(url, role) {
    if (!this.device) throw new Error("Initialize the WebGPU renderer before loading glTF assets.");
    const response = await fetch(url);
    if (!response.ok) throw new Error(`Could not load glTF asset ${url}: HTTP ${response.status}`);
    const gltf = await response.json();
    if (gltf.asset?.version !== "2.0") throw new Error(`${url} is not a glTF 2.0 asset.`);

    const buffers = await Promise.all((gltf.buffers ?? []).map(async (buffer) => {
      const result = await fetch(new URL(buffer.uri, new URL(url, window.location.href)));
      if (!result.ok) throw new Error(`Could not load glTF buffer for ${url}: HTTP ${result.status}`);
      const bytes = await result.arrayBuffer();
      if (bytes.byteLength < buffer.byteLength) throw new Error(`Truncated glTF buffer in ${url}.`);
      return bytes;
    }));
    const images = await Promise.all((gltf.images ?? []).map(async (image) => {
      if (image.uri) {
        const result = await fetch(new URL(image.uri, new URL(url, window.location.href)));
        if (!result.ok) throw new Error(`Could not load glTF image for ${url}: HTTP ${result.status}`);
        return createImageBitmap(await result.blob());
      }
      const view = gltf.bufferViews?.[image.bufferView];
      if (!view) throw new Error(`Unsupported image reference in ${url}.`);
      const blob = new Blob([new Uint8Array(buffers[view.buffer], view.byteOffset ?? 0, view.byteLength)], {
        type: image.mimeType ?? "image/png",
      });
      return createImageBitmap(blob);
    }));
    const textures = images.map((image) => {
      const texture = this.device.createTexture({
        size: [image.width, image.height],
        format: "rgba8unorm-srgb",
        usage: GPUTextureUsage.TEXTURE_BINDING | GPUTextureUsage.COPY_DST,
      });
      this.device.queue.copyExternalImageToTexture({ source: image }, { texture }, [image.width, image.height]);
      return texture;
    });
    const whiteTexture = this.createWhiteTexture();
    const materials = (gltf.materials ?? []).map((material) => {
      const pbr = material.pbrMetallicRoughness ?? {};
      const textureIndex = pbr.baseColorTexture?.index;
      const source = textureIndex === undefined ? undefined : gltf.textures?.[textureIndex]?.source;
      return {
        color: pbr.baseColorFactor ?? [1, 1, 1, 1],
        emissive: [...(material.emissiveFactor ?? [0, 0, 0]), 0],
        texture: source === undefined ? whiteTexture : textures[source],
      };
    });
    if (materials.length === 0) {
      materials.push({ color: [1, 1, 1, 1], emissive: [0, 0, 0, 0], texture: whiteTexture });
    }

    const access = (index) => readAccessor(gltf, buffers, index);
    const nodes = gltf.nodes ?? [];
    const scene = gltf.scenes?.[gltf.scene ?? 0];
    const roots = scene?.nodes ?? nodes.map((_, index) => index);
    const instances = [];
    const visit = (nodeIndex, parentMatrix) => {
      const node = nodes[nodeIndex];
      if (!node) throw new Error(`Invalid node index in ${url}.`);
      const matrix = multiplyMat4(parentMatrix, nodeTransform(node));
      if ((role === "drone" || role === "tracked") && node.camera !== undefined) {
        if (role === "tracked") {
          this.trackedCameraLocal = matrix;
        } else {
          this.quadcopterCameraLocal = matrix;
        }
        if (role === this.activeVehicleRole) this.activeVehicleCameraLocal = matrix;
      }
      if (node.mesh !== undefined) {
        const mesh = gltf.meshes?.[node.mesh];
        if (!mesh) throw new Error(`Invalid mesh reference in ${url}.`);
        for (const primitive of mesh.primitives ?? []) {
          if (primitive.mode !== undefined && primitive.mode !== 4) {
            throw new Error(`Only triangle primitives are supported in ${url}.`);
          }
          const positions = access(primitive.attributes.POSITION);
          const normals = access(primitive.attributes.NORMAL);
          const uvs = access(primitive.attributes.TEXCOORD_0);
          const vertexData = new Float32Array((positions.length / 3) * 8);
          for (let vertex = 0; vertex < positions.length / 3; vertex += 1) {
            const point = transformPoint(matrix, positions.subarray(vertex * 3, vertex * 3 + 3), 1);
            const normal = normalize3(transformPoint(matrix, normals.subarray(vertex * 3, vertex * 3 + 3), 0));
            vertexData.set(point, vertex * 8);
            vertexData.set(normal, vertex * 8 + 3);
            vertexData.set(uvs.subarray(vertex * 2, vertex * 2 + 2), vertex * 8 + 6);
          }
          const indices = primitive.indices === undefined
            ? new Uint32Array(positions.length / 3).map((_, index) => index)
            : access(primitive.indices);
          const vertexBuffer = this.device.createBuffer({
            size: vertexData.byteLength,
            usage: GPUBufferUsage.VERTEX | GPUBufferUsage.COPY_DST,
          });
          this.device.queue.writeBuffer(vertexBuffer, 0, vertexData);
          const indexData = indices instanceof Uint32Array ? indices : Uint32Array.from(indices);
          const indexBuffer = this.device.createBuffer({
            size: indexData.byteLength,
            usage: GPUBufferUsage.INDEX | GPUBufferUsage.COPY_DST,
          });
          this.device.queue.writeBuffer(indexBuffer, 0, indexData);
          const material = materials[primitive.material ?? 0] ?? materials[0];
          const uniformBuffer = this.device.createBuffer({
            size: 240,
            usage: GPUBufferUsage.UNIFORM | GPUBufferUsage.COPY_DST,
          });
          const bindGroup = this.device.createBindGroup({
            layout: this.pipeline.getBindGroupLayout(0),
            entries: [
              { binding: 0, resource: { buffer: uniformBuffer } },
              { binding: 1, resource: material.texture.createView() },
              { binding: 2, resource: this.sampler },
            ],
          });
          instances.push({
            role,
            vertexBuffer,
            indexBuffer,
            indexCount: indexData.length,
            bindGroup,
            uniformBuffer,
            color: material.color,
            emissive: material.emissive,
          });
        }
      }
      for (const child of node.children ?? []) visit(child, matrix);
    };
    for (const root of roots) visit(root, identityMat4());
    this.meshes.push(...instances);
    return instances.length;
  }

  createWhiteTexture() {
    const texture = this.device.createTexture({
      size: [1, 1],
      format: "rgba8unorm-srgb",
      usage: GPUTextureUsage.TEXTURE_BINDING | GPUTextureUsage.COPY_DST,
    });
    this.device.queue.writeTexture(
      { texture },
      new Uint8Array([255, 255, 255, 255]),
      { bytesPerRow: 4 },
      [1, 1],
    );
    return texture;
  }

  bindCameraControls() {
    this.canvas.addEventListener("pointerdown", (event) => {
      if (this.firstPerson) return;
      this.activePointers.set(event.pointerId, { x: event.clientX, y: event.clientY });
      this.canvas.setPointerCapture(event.pointerId);
      if (this.activePointers.size === 1) {
        this.drag = { x: event.clientX, y: event.clientY, id: event.pointerId };
      } else if (this.activePointers.size === 2) {
        this.drag = null;
        this.pinchDistance = this.getPinchDistance();
      }
    });
    this.canvas.addEventListener("pointermove", (event) => {
      const pointer = this.activePointers.get(event.pointerId);
      if (!pointer) return;
      pointer.x = event.clientX;
      pointer.y = event.clientY;
      if (this.activePointers.size === 2) {
        const distance = this.getPinchDistance();
        if (this.pinchDistance && distance > 0) this.zoomBy(this.pinchDistance / distance);
        this.pinchDistance = distance;
        return;
      }
      if (!this.drag || this.drag.id !== event.pointerId) return;
      this.cameraAzimuth -= (event.clientX - this.drag.x) * 0.008;
      this.cameraElevation = Math.max(
        0.12,
        Math.min(1.25, this.cameraElevation + (event.clientY - this.drag.y) * 0.006),
      );
      this.drag.x = event.clientX;
      this.drag.y = event.clientY;
    });
    const finishPointer = (event) => {
      this.activePointers.delete(event.pointerId);
      this.drag = null;
      this.pinchDistance = null;
    };
    this.canvas.addEventListener("pointerup", finishPointer);
    this.canvas.addEventListener("pointercancel", finishPointer);
    this.canvas.addEventListener("lostpointercapture", finishPointer);
    this.canvas.parentElement.addEventListener("wheel", (event) => {
      if (this.firstPerson) return;
      event.preventDefault();
      const unit = event.deltaMode === WheelEvent.DOM_DELTA_LINE
        ? 16
        : event.deltaMode === WheelEvent.DOM_DELTA_PAGE
          ? this.canvas.clientHeight
          : 1;
      this.zoomBy(Math.exp(event.deltaY * unit * 0.0012));
    }, { passive: false });
  }

  getPinchDistance() {
    const [first, second] = this.activePointers.values();
    return first && second ? Math.hypot(first.x - second.x, first.y - second.y) : 0;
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
    const viewProjection = makeViewProjection(
      this.canvas.width / this.canvas.height,
      this.cameraAzimuth,
      this.cameraElevation,
      this.cameraDistance,
      this.firstPerson ? cameraPose : null,
      this.activeVehicleCameraLocal,
      this.activeScenario === "wind-tunnel" ? [0, 0, 1.55] : [5, 0.5, 1.2],
    );
    const encoder = this.device.createCommandEncoder();
    const droneModel = cameraPose
      ? droneModelMatrix(cameraPose.position, cameraPose.attitude)
      : identityMat4();
    const spotlightPosition = transformPoint(droneModel, [0.14, 0, 0.085], 1);
    const spotlightDirection = normalize3(transformPoint(droneModel, [1, 0, 0], 0));
    const skyPass = encoder.beginRenderPass({
      colorAttachments: [{
        view: this.context.getCurrentTexture().createView(),
        clearValue: { r: 0.12, g: 0.3, b: 0.48, a: 1 },
        loadOp: "clear",
        storeOp: "store",
      }],
    });
    skyPass.setPipeline(this.skyPipeline);
    skyPass.draw(3);
    skyPass.end();

    const pass = encoder.beginRenderPass({
      colorAttachments: [{
        view: this.context.getCurrentTexture().createView(),
        loadOp: "load",
        storeOp: "store",
      }],
      depthStencilAttachment: {
        view: this.depthTexture.createView(),
        depthClearValue: 1,
        depthLoadOp: "clear",
        depthStoreOp: "store",
      },
    });
    for (const mesh of this.meshes) {
      if ((mesh.role === "drone" || mesh.role === "tracked")
        && mesh.role !== this.activeVehicleRole) continue;
      if (this.firstPerson && mesh.role === this.activeVehicleRole) continue;
      if (mesh.role === "world" && this.activeScenario !== "hill-course") continue;
      if (mesh.role === "wind-tunnel" && this.activeScenario !== "wind-tunnel") continue;
      const model = mesh.role === this.activeVehicleRole && cameraPose
        ? droneModelMatrix(cameraPose.position, cameraPose.attitude)
        : identityMat4();
      const uniforms = new Float32Array(60);
      uniforms.set(viewProjection, 0);
      uniforms.set(model, 16);
      uniforms.set(mesh.color, 32);
      uniforms.set(mesh.emissive, 36);
      uniforms.set([
        ...this.directionalLightDirection,
        this.directionalLightIntensity,
      ], 40);
      uniforms.set([
        ...this.directionalLightColor,
        Number(this.directionalLightEnabled),
      ], 44);
      uniforms.set([
        ...spotlightPosition,
        this.droneSpotlightIntensity,
      ], 48);
      uniforms.set([
        ...spotlightDirection,
        this.droneSpotlightOuterCos,
      ], 52);
      uniforms.set([
        1,
        0.88,
        0.72,
        this.droneSpotlightInnerCos,
      ], 56);
      this.device.queue.writeBuffer(mesh.uniformBuffer, 0, uniforms);
      pass.setPipeline(this.pipeline);
      pass.setBindGroup(0, mesh.bindGroup);
      pass.setVertexBuffer(0, mesh.vertexBuffer);
      pass.setIndexBuffer(mesh.indexBuffer, "uint32");
      pass.drawIndexed(mesh.indexCount);
    }

    this.device.queue.writeBuffer(this.uniformBuffer, 0, viewProjection);
    pass.setPipeline(this.linePipeline);
    pass.setBindGroup(0, this.lineBindGroup);
    pass.setVertexBuffer(0, this.vertexBuffer);
    pass.draw(vertexCount);
    pass.end();
    this.device.queue.submit([encoder.finish()]);
  }
}

function makeViewProjection(aspect, azimuth, elevation, distance, cameraPose, cameraLocal, orbitTarget) {
  if (cameraPose) {
    const cameraWorld = multiplyMat4(
      droneModelMatrix(cameraPose.position, cameraPose.attitude),
      cameraLocal,
    );
    const eye = transformPoint(cameraWorld, [0, 0, 0], 1);
    const forward = normalize3(transformPoint(cameraWorld, [0, 0, -1], 0));
    const up = normalize3(transformPoint(cameraWorld, [0, 1, 0], 0));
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

  const target = orbitTarget;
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

function readAccessor(gltf, buffers, accessorIndex) {
  const accessor = gltf.accessors?.[accessorIndex];
  if (!accessor) throw new Error(`Invalid accessor index ${accessorIndex}.`);
  if (accessor.sparse) throw new Error("Sparse glTF accessors are not supported by the in-house loader.");
  const view = gltf.bufferViews?.[accessor.bufferView];
  if (!view) throw new Error(`Missing buffer view for accessor ${accessorIndex}.`);
  const components = { SCALAR: 1, VEC2: 2, VEC3: 3, VEC4: 4, MAT2: 4, MAT3: 9, MAT4: 16 }[accessor.type];
  const componentBytes = { 5120: 1, 5121: 1, 5122: 2, 5123: 2, 5125: 4, 5126: 4 }[accessor.componentType];
  if (!components || !componentBytes) throw new Error(`Unsupported glTF accessor format in ${accessorIndex}.`);
  const buffer = buffers[view.buffer];
  const start = view.byteOffset ?? 0;
  const stride = view.byteStride ?? components * componentBytes;
  const data = new DataView(buffer);
  const read = {
    5120: (offset) => data.getInt8(offset),
    5121: (offset) => data.getUint8(offset),
    5122: (offset) => data.getInt16(offset, true),
    5123: (offset) => data.getUint16(offset, true),
    5125: (offset) => data.getUint32(offset, true),
    5126: (offset) => data.getFloat32(offset, true),
  }[accessor.componentType];
  const output = accessor.componentType === 5126
    ? new Float32Array(accessor.count * components)
    : new Uint32Array(accessor.count * components);
  const accessorOffset = accessor.byteOffset ?? 0;
  for (let item = 0; item < accessor.count; item += 1) {
    for (let component = 0; component < components; component += 1) {
      output[item * components + component] =
        read(start + accessorOffset + item * stride + component * componentBytes);
    }
  }
  return output;
}

function identityMat4() {
  return new Float32Array([
    1, 0, 0, 0,
    0, 1, 0, 0,
    0, 0, 1, 0,
    0, 0, 0, 1,
  ]);
}

function multiplyMat4(a, b) {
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

function nodeTransform(node) {
  if (node.matrix) return new Float32Array(node.matrix);
  const translation = node.translation ?? [0, 0, 0];
  const rotation = node.rotation ?? [0, 0, 0, 1];
  const scale = node.scale ?? [1, 1, 1];
  const [x, y, z, w] = rotation;
  const [sx, sy, sz] = scale;
  return new Float32Array([
    (1 - 2 * (y * y + z * z)) * sx,
    (2 * (x * y + z * w)) * sx,
    (2 * (x * z - y * w)) * sx,
    0,
    (2 * (x * y - z * w)) * sy,
    (1 - 2 * (x * x + z * z)) * sy,
    (2 * (y * z + x * w)) * sy,
    0,
    (2 * (x * z + y * w)) * sz,
    (2 * (y * z - x * w)) * sz,
    (1 - 2 * (x * x + y * y)) * sz,
    0,
    translation[0], translation[1], translation[2], 1,
  ]);
}

function transformPoint(matrix, point, w) {
  return [
    matrix[0] * point[0] + matrix[4] * point[1] + matrix[8] * point[2] + matrix[12] * w,
    matrix[1] * point[0] + matrix[5] * point[1] + matrix[9] * point[2] + matrix[13] * w,
    matrix[2] * point[0] + matrix[6] * point[1] + matrix[10] * point[2] + matrix[14] * w,
  ];
}

function droneModelMatrix(position, attitude) {
  const x = rotateVector([1, 0, 0], attitude);
  const y = rotateVector([0, 1, 0], attitude);
  const z = rotateVector([0, 0, 1], attitude);
  return new Float32Array([
    ...x, 0,
    ...y, 0,
    ...z, 0,
    position[0], position[1], position[2], 1,
  ]);
}

function normalize3(vector) {
  const magnitude = Math.hypot(vector[0], vector[1], vector[2]) || 1;
  return [vector[0] / magnitude, vector[1] / magnitude, vector[2] / magnitude];
}

function colorTemperatureToRgb(temperature) {
  const kelvin = Math.max(1000, Math.min(40000, temperature)) / 100;
  const red = kelvin <= 66
    ? 255
    : 329.698727446 * ((kelvin - 60) ** -0.1332047592);
  const green = kelvin <= 66
    ? 99.4708025861 * Math.log(kelvin) - 161.1195681661
    : 288.1221695283 * ((kelvin - 60) ** -0.0755148492);
  const blue = kelvin >= 66
    ? 255
    : kelvin <= 19
      ? 0
      : 138.5177312231 * Math.log(kelvin - 10) - 305.0447927307;
  return [red, green, blue].map((channel) => Math.max(0, Math.min(255, channel)) / 255);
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
