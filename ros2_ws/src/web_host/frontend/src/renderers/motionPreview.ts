// Independent display geometry; no ROS/store imports or motor commands.
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import URDFLoader from '/vendor/URDFLoader.js';
import { syncHipsLinkage } from './hipsLinkage';

function disposeModel(model: any) {
  const geometries = new Set<any>(), materials = new Set<any>(), textures = new Set<any>();
  model.traverse((o: any) => {
    if (o.geometry) geometries.add(o.geometry);
    for (const material of (Array.isArray(o.material) ? o.material : [o.material])) {
      if (!material) continue;
      materials.add(material);
      for (const value of Object.values(material) as any[]) if (value?.isTexture) textures.add(value);
    }
  });
  for (const resource of [...geometries, ...materials, ...textures]) resource.dispose();
}

function footBranches({ names, parents }: { names: string[]; parents: number[] }) {
  const named = new Set(names.flatMap((name, i) => /foot|toe|ankle/i.test(name) ? [i] : []));
  const belowFoot = (index: number) => {
    for (let parent = parents[index]!; parent >= 0; parent = parents[parent]!) {
      if (named.has(parent)) return true;
    }
    return false;
  };
  return {
    roots: [...named].filter(index => !belowFoot(index)),
    indices: names.flatMap((_, i) => named.has(i) || belowFoot(i) ? [i] : []),
  };
}

function kinematicRoot({ names, parents }: { names: string[]; parents: number[] }) {
  let index = Math.max(0, parents.indexOf(-1));
  const seen = new Set<number>();
  while (/^world$/i.test(names[index] || '') && !seen.has(index)) {
    seen.add(index);
    const children = parents.flatMap((parent, child) => parent === index ? [child] : []);
    if (children.length !== 1) break;
    index = children[0]!;
  }
  return index;
}

function lowestCommonAncestor(parents: number[], indices: number[]) {
  if (!indices.length) return Math.max(0, parents.indexOf(-1));
  const ancestors = (start: number) => {
    const chain: number[] = [];
    const seen = new Set<number>();
    for (let i = start; i >= 0 && !seen.has(i); i = parents[i]!) {
      seen.add(i);
      chain.push(i);
    }
    return chain;
  };
  let common = ancestors(indices[0]!);
  for (let k = 1; k < indices.length; k++) {
    const set = new Set(ancestors(indices[k]!));
    common = common.filter(i => set.has(i));
  }
  return common[0] ?? Math.max(0, parents.indexOf(-1));
}

export function createMotionPreview(
  canvas: HTMLCanvasElement,
  data: any,
  { onModelStatus = () => {}, live = false }: { onModelStatus?: (status: string) => void; live?: boolean } = {},
) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0x131b1f);
  scene.add(new THREE.HemisphereLight(0xe9f1ff, 0x263134, 2));
  const light = new THREE.DirectionalLight(0xffffff, 2.5);
  light.position.set(2, -3, 4);
  scene.add(light);
  const camera = new THREE.PerspectiveCamera(42, 1, .01, 100);
  camera.up.set(0, 0, 1);
  camera.position.set(3.2, -3, 2.3);
  const controls = new OrbitControls(camera, canvas);
  controls.target.set(0, .7, .8);
  controls.enableDamping = true;
  const grid = new THREE.GridHelper(8, 40, 0x3a4b50, 0x202d30);
  grid.rotation.x = Math.PI / 2;
  scene.add(grid);
  const robotToSource = new THREE.Matrix3().set(...data.source_to_robot.flat()).transpose();
  const robotToSourceRotation = new THREE.Quaternion().setFromRotationMatrix(
    new THREE.Matrix4().setFromMatrix3(robotToSource));
  const rootRotation = (index: number) => new THREE.Quaternion().fromArray(
    data.robot.root_quaternions?.[index] || [0, 0, 0, 1]);
  const displayRotation = (index: number) => robotToSourceRotation.clone().multiply(rootRotation(index));
  const groups = [data.source, data.robot].map((skeleton, index) => {
    const geometry = new THREE.BufferGeometry();
    const edges = skeleton.parents.flatMap((parent: number, child: number) => parent < 0 ? [] : [parent, child]);
    geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(edges.length * 3), 3));
    const material = new THREE.LineBasicMaterial({ color: index ? 0x85dfb8 : 0x86bcea });
    const lines = new THREE.LineSegments(geometry, material);
    scene.add(lines);
    const pointGeometry = new THREE.BufferGeometry();
    pointGeometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(skeleton.names.length * 3), 3));
    const pointMaterial = new THREE.PointsMaterial({ color: index ? 0x85dfb8 : 0x86bcea, size: .025 });
    const points = new THREE.Points(pointGeometry, pointMaterial);
    scene.add(points);
    return { skeleton, edges, geometry, material, pointGeometry, pointMaterial, lines, points };
  });
  const floorOffsets = groups.map(({ skeleton }, side) => -Math.min(...skeleton.frames[0].map(
    (point: [number, number, number]) => side
      ? new THREE.Vector3(...point).applyQuaternion(displayRotation(0)).z
      : point[2])));
  const sourceFeet = footBranches(data.source), robotFeet = footBranches(data.robot);
  const robotRoot = kinematicRoot(data.robot);
  const robotAnchor = robotFeet.roots.length >= 2
    ? lowestCommonAncestor(data.robot.parents, robotFeet.roots)
    : robotRoot;
  const robotAnchorPoint = (index: number) =>
    new THREE.Vector3(...data.robot.frames[index][robotAnchor]).applyQuaternion(displayRotation(index));
  const robotRootHeight = (index: number) =>
    new THREE.Vector3(...data.robot.frames[index][robotRoot]).applyQuaternion(displayRotation(index)).z;
  const skeletonAnchor0Z = robotAnchorPoint(0).z;
  const supportHeight = sourceFeet.roots.length >= 2 && robotFeet.roots.length >= 2;
  const sourceFootHeights = supportHeight ? data.source.frames.map((points: number[][]) =>
    Math.min(...sourceFeet.indices.map(index => points[index]![2]!))) : [];
  const sourceFloor = supportHeight ? [...sourceFootHeights].sort((a, b) => a - b)[
    Math.floor((sourceFootHeights.length - 1) * .05)] : 0;
  if (supportHeight) floorOffsets[0] = -sourceFloor;
  const sourceRoot = Math.max(0, data.source.names.indexOf(data.robot.root_rotation_source));
  const sourceReferenceHeight = data.source.frames[0][sourceRoot][2] - sourceFloor;
  const robotFootHeight = (index: number) => Math.min(...robotFeet.indices.map(id =>
    new THREE.Vector3(...data.robot.frames[index][id]).applyQuaternion(displayRotation(index)).z));
  const scaleHeight = (height: number) => height > 1e-6 && sourceReferenceHeight > 1e-6
    ? height / sourceReferenceHeight : 1;
  let heightScale = supportHeight ? scaleHeight(robotRootHeight(0) - robotFootHeight(0)) : 1;
  const airborneHeight = (index: number) => Math.max(0, sourceFootHeights[index] - sourceFloor) * heightScale;
  const supportHeights: (number | undefined)[] = [];
  const anchorOffsets: ([number, number, number] | undefined)[] = [];
  let footLinks: any[] = [];
  let anchorLink: any = null;
  let anchorZ0 = skeletonAnchor0Z;
  const soleHeight = () => Math.min(...footLinks.map(link => new THREE.Box3().setFromObject(link, !live).min.z));
  let frame = 0;
  let model: any = null, placement: THREE.Group | null = null, disposed = false, grounded = false;

  function show(index: number) {
    frame = Math.max(0, Math.min(index, data.times.length - 1));
    const skeletonAnchor = robotAnchorPoint(frame);
    let anchorX = skeletonAnchor.x, anchorY = skeletonAnchor.y, anchorZ = skeletonAnchor.z;
    if (model && placement && data.robot.joint_positions) {
      placement.quaternion.copy(displayRotation(frame));
      model.setJointValues(Object.fromEntries(data.robot.joint_names.map(
        (name: string, i: number) => [name, data.robot.joint_positions[frame][i]])));
      syncHipsLinkage(model);
      const needAnchor = Boolean(anchorLink) && anchorOffsets[frame] === undefined;
      const needSupport = supportHeight && grounded && footLinks.length >= 2 && supportHeights[frame] === undefined;
      if (needAnchor || needSupport) {
        placement.position.set(0, 1.5, 0);
        placement.updateMatrixWorld(true);
        if (needAnchor) {
          const worldAnchor = anchorLink.getWorldPosition(new THREE.Vector3());
          anchorOffsets[frame] = [worldAnchor.x, worldAnchor.y - 1.5, worldAnchor.z];
        }
        if (needSupport) {
          supportHeights[frame] = -soleHeight() + airborneHeight(frame);
        }
      }
      if (anchorOffsets[frame] !== undefined) {
        [anchorX, anchorY, anchorZ] = anchorOffsets[frame]!;
      }
      placement.position.x = -anchorX;
      placement.position.y = 1.5 - anchorY;
    }
    if (supportHeight) {
      if (grounded && placement && footLinks.length >= 2) {
        floorOffsets[1] = supportHeights[frame]!;
      } else floorOffsets[1] = -robotFootHeight(frame) + airborneHeight(frame);
      if (placement) placement.position.z = floorOffsets[1]!;
    } else if (placement) {
      placement.position.z = floorOffsets[1]! - (anchorZ - anchorZ0);
    }
    groups.forEach(({ skeleton, edges, geometry, pointGeometry }, side) => {
      const raw = skeleton.frames[frame];
      const points = raw.map(([x, y, z]: [number, number, number]) => {
        const p = new THREE.Vector3(x, y, z);
        if (side) {
          p.applyQuaternion(displayRotation(frame));
          p.x -= skeletonAnchor.x;
          p.y += 1.5 - skeletonAnchor.y;
          p.z += supportHeight ? floorOffsets[1]! : floorOffsets[1]! - (skeletonAnchor.z - skeletonAnchor0Z);
        } else {
          p.x -= raw[0][0];
          p.y -= raw[0][1];
          p.z += floorOffsets[0]!;
        }
        return p;
      });
      const positions = geometry.attributes.position;
      edges.forEach((id: number, i: number) => positions.setXYZ(i, points[id].x, points[id].y, points[id].z));
      positions.needsUpdate = true;
      const vertices = pointGeometry.attributes.position;
      points.forEach((p: THREE.Vector3, i: number) => vertices.setXYZ(i, p.x, p.y, p.z));
      vertices.needsUpdate = true;
      geometry.computeBoundingSphere();
      pointGeometry.computeBoundingSphere();
    });
  }

  if (data.robot.urdf && data.robot.joint_positions) {
    onModelStatus('正在加载机器人模型…');
    const doc = new DOMParser().parseFromString(data.robot.urdf, 'text/xml');
    const expected = doc.querySelectorAll('link > visual > geometry > mesh').length;
    const manager = new THREE.LoadingManager();
    manager.setURLModifier(raw => {
      const url = new URL(raw, location.origin);
      if (url.origin !== location.origin || !url.pathname.startsWith('/robot_sim/'))
        throw Error('缺少工程内模型网格');
      if (/\.(?:stl|dae)$/i.test(url.pathname)) url.searchParams.set('v', '4');
      return url.href;
    });
    const loader = new URDFLoader(manager);
    loader.packages = { robot_sim: '/robot_sim', robot_description: '/robot_sim' };
    loader.parseCollision = false;
    let pending = 0, loaded = 0;
    function finish() {
      if (disposed || !model || !placement || pending) return;
      let meshes = 0;
      model.traverse((o: any) => { if (o.isMesh) meshes++; });
      const complete = meshes > 0 && loaded === expected;
      if (complete && !grounded) {
        model.setJointValues(Object.fromEntries(data.robot.joint_names.map(
          (name: string, i: number) => [name, data.robot.joint_positions[0][i]])));
        syncHipsLinkage(model);
        placement.position.set(0, 1.5, 0);
        placement.quaternion.copy(displayRotation(0));
        placement.updateMatrixWorld(true);
        footLinks = robotFeet.roots.map(index => model.links[data.robot.names[index]]).filter(Boolean);
        anchorLink = model.links[data.robot.names[robotAnchor]] || null;
        anchorOffsets.length = 0;
        if (anchorLink) {
          const worldAnchor0 = anchorLink.getWorldPosition(new THREE.Vector3());
          anchorOffsets[0] = [worldAnchor0.x, worldAnchor0.y - 1.5, worldAnchor0.z];
          anchorZ0 = worldAnchor0.z;
        }
        const rootLink = model.links[data.robot.names[robotRoot]] || null;
        const rootZ0 = rootLink ? rootLink.getWorldPosition(new THREE.Vector3()).z : robotRootHeight(0);
        floorOffsets[1] = -(supportHeight && footLinks.length >= 2 ? soleHeight()
          : new THREE.Box3().setFromObject(model).min.z);
        if (supportHeight) heightScale = scaleHeight(rootZ0 + floorOffsets[1]!);
        placement.position.set(
          -(anchorOffsets[0]?.[0] ?? robotAnchorPoint(0).x),
          1.5 - (anchorOffsets[0]?.[1] ?? robotAnchorPoint(0).y),
          floorOffsets[1]!,
        );
        grounded = true;
        show(frame);
      }
      groups[1]!.lines.visible = groups[1]!.points.visible = !complete;
      onModelStatus(complete ? '机器人实体模型' : meshes
        ? '部分网格缺失，保留骨架' : '未找到模型网格，显示骨架');
    }
    loader.loadMeshCb = (path, assetManager, material, done) => {
      pending++;
      const complete = (object: any, error?: any) => {
        pending--;
        if (disposed) { if (object) disposeModel(object); else material?.dispose(); return; }
        if (object) loaded++;
        done(object, error);
        finish();
      };
      try {
        if (!/\.(stl|dae)$/i.test(new URL(path, location.origin).pathname))
          throw Error('仅支持 STL 或 DAE 网格');
        loader.defaultMeshLoader(path, assetManager, material, complete);
      } catch (error) { complete(null, error); }
    };
    try {
      const name = doc.documentElement.getAttribute('name') || '';
      model = loader.parse(doc, `/robot_sim/models/${encodeURIComponent(name)}/urdf/`);
      if (data.robot.ignore_limits === true) {
        (Object.values(model.joints) as any[]).forEach(joint => { joint.ignoreLimits = true; });
      }
      const initialAnchor = robotAnchorPoint(0);
      placement = new THREE.Group();
      placement.quaternion.copy(displayRotation(0));
      placement.position.set(-initialAnchor.x, 1.5 - initialAnchor.y, floorOffsets[1]!);
      placement.add(model);
      scene.add(placement);
      finish();
    } catch {
      onModelStatus('模型加载失败，显示骨架');
    }
  } else onModelStatus('机器人骨架');

  const resize = new ResizeObserver(() => {
    const rect = canvas.getBoundingClientRect();
    if (!rect.width || !rect.height) return;
    renderer.setSize(rect.width, rect.height, false);
    camera.aspect = rect.width / rect.height;
    camera.updateProjectionMatrix();
  });
  resize.observe(canvas);
  const render = () => { controls.update(); renderer.render(scene, camera); };
  renderer.setAnimationLoop(render);
  show(0);

  return {
    show,
    setActive(active: boolean) { renderer.setAnimationLoop(active ? render : null); },
    updateLiveFrame(pose: any) {
      data.times[1] = 1;
      data.source.frames[1] = pose.source;
      data.robot.frames[1] = pose.robot;
      data.robot.joint_positions[1] = pose.joint_positions;
      data.robot.root_quaternions[1] = pose.root_quaternion;
      anchorOffsets[1] = undefined;
      if (supportHeight) {
        sourceFootHeights[1] = Math.min(...sourceFeet.indices.map(id => pose.source[id][2]));
        supportHeights[1] = undefined;
      }
      show(1);
    },
    dispose() {
      disposed = true;
      renderer.setAnimationLoop(null);
      resize.disconnect();
      controls.dispose();
      if (model) disposeModel(model);
      groups.forEach(g => [g.geometry, g.material, g.pointGeometry, g.pointMaterial].forEach(r => r.dispose()));
      grid.geometry.dispose();
      (Array.isArray(grid.material) ? grid.material : [grid.material]).forEach(m => m.dispose());
      renderer.dispose();
    },
  };
}
