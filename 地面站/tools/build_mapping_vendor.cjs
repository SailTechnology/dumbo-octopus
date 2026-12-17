// Build once with three@0.169.0, lucide@1.8.0 and esbuild@0.25.12. Runtime is fully offline.
const path = require('node:path');
const fs = require('node:fs');
const {buildSync} = require('esbuild');
const icons = require('lucide');
const root = name => path.dirname(require.resolve(name)).split(/[/\\](?:dist|build)(?:[/\\]|$)/)[0];
const license = name => fs.readFileSync(path.join(root(name), 'LICENSE'), 'utf8');
const symbols = Object.fromEntries(['Play','Pause','StepBack','StepForward','Download','FolderOpen',
  'RotateCcw','ArrowDownUp','ZoomIn','ZoomOut','Box','Snowflake','Radio','Upload'].map(name => [name, icons[name]]));
const contents = `
  export {Scene, Group, Vector3, Mesh, MeshStandardMaterial, MeshBasicMaterial, BufferGeometry,
    BufferAttribute, LineBasicMaterial, LineLoop, HemisphereLight, DirectionalLight, GridHelper,
    DoubleSide, OrthographicCamera, WebGLRenderer, SRGBColorSpace} from "three";
  export {OrbitControls} from "three/addons/controls/OrbitControls.js";
  export const symbols = ${JSON.stringify(symbols)};
`;
buildSync({
  stdin: {contents, resolveDir: __dirname},
  nodePaths: [path.dirname(root('three'))],
  bundle: true, format: 'esm', minify: true, target: 'es2022',
  banner: {js: `/*! three r169\n${license('three')}\nlucide 1.8.0\n${license('lucide')} */`},
  outfile: path.resolve(__dirname, '../web/vendor/r66-three.js')
});
