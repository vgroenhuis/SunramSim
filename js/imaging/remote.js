// Load a DICOM series from a URL: a manifest (JSON) that lists the files relative to itself.
// Format "xnat-scans/1", served by the TechMed scans browser: { title, files: ["dicom/0001.dcm", ...] }.
// Open SunramSim with ?scan=<manifest URL> to load it on start.

export async function fetchManifestFiles(manifestUrl, onProgress) {
  const r = await fetch(manifestUrl);
  if (!r.ok) throw new Error(r.status === 404 ? 'scan link expired or unknown' : `manifest: HTTP ${r.status}`);
  const m = await r.json();
  if (!Array.isArray(m.files) || !m.files.length) throw new Error('manifest lists no files');
  const urls = m.files.map((f) => new URL(f, r.url).href);
  const files = new Array(urls.length);
  let next = 0, done = 0;
  const worker = async () => {
    while (next < urls.length) {
      const i = next++;
      const fr = await fetch(urls[i]);
      if (!fr.ok) throw new Error(`file ${i + 1}: HTTP ${fr.status}`);
      files[i] = new File([await fr.blob()], urls[i].split('/').pop());
      onProgress?.(++done, urls.length);
    }
  };
  await Promise.all(Array.from({ length: 6 }, worker));
  return { title: m.title || '', files };
}
