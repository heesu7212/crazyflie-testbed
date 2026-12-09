// Runs Python (Pyodide) off the page's main thread, so a slow or stuck controller
// never freezes the page; the page can end it with worker.terminate().
let py = null;

async function boot(indexURL) {
  importScripts(indexURL + 'pyodide.js');
  py = await loadPyodide({ indexURL });
  try { await py.loadPackage('numpy'); } catch (e) { /* plain-Python fallback in websim.py */ }
  for (const name of ['websim.py', 'paths.py']) {
    const code = await (await fetch('py/' + name, { cache: 'no-cache' })).text();
    py.FS.writeFile('/home/pyodide/' + name, code);
  }
  py.runPython('import sys; sys.path.insert(0, "/home/pyodide"); import websim');
}

self.onmessage = async (e) => {
  const m = e.data;
  try {
    if (m.type === 'boot') { await boot(m.indexURL); postMessage({ type: 'ready' }); return; }
    if (m.type === 'run') {
      // Load any package the student's code imports (numpy, scipy, ...) if Pyodide has it.
      try { await py.loadPackagesFromImports(m.controller + '\n' + m.path); } catch (err) { /* reported by the import itself */ }
      const fly = py.globals.get('websim').fly;
      const res = fly(m.controller, m.path);
      const out = res.toJs({ dict_converter: Object.fromEntries });
      res.destroy(); fly.destroy();
      postMessage({ type: 'result', result: out });
    }
  } catch (err) {
    postMessage({ type: 'error', message: String(err && err.message || err) });
  }
};
