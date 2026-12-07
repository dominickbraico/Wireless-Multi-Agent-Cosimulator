#!/usr/bin/env python3
"""Download an Isaac Sim environment (a USD file on NVIDIA's public asset bucket) and every file it depends on into a local mirror, so the
simulator container, which has no internet, can load it.

    tools/fetch_isaac_world.sh <url of the .usd>          (the wrapper runs this script in the Isaac Sim image, which has the USD libraries)

Mirror: COSIM_ISAAC_WORLDS (default ~/.cache/cosim/isaac_worlds), keeping the bucket's key paths (Assets/Isaac/4.5/...), so the relative
paths inside the layers resolve locally. The fetch follows, from the root layer: sublayers, references and payloads (UsdUtils.ExtractExternalReferences),
every asset-valued attribute and metadata (textures, MDL modules, ...), and inside MDL modules texture paths and relative module imports.
Files already in the mirror are not downloaded again, but layers are always read, so an interrupted fetch completes on the next run.
Written to the mirror: <root>.fetch.json, the list of downloaded files, and the paths that could not be fetched (missing on the bucket or
outside it). Missing files are reported, not fatal: a missing texture shows as a default material, a missing reference as an absent object.
"""
import concurrent.futures as cf
import json
import os
import re
import sys
import urllib.error
import urllib.parse
import urllib.request

from pxr import Sdf, UsdUtils

BUCKET = "https://omniverse-content-production.s3-us-west-2.amazonaws.com/"
LAYER_EXT = (".usd", ".usda", ".usdc")
MDL_TEX = re.compile(r'"([^"]+\.(?:png|jpg|jpeg|exr|hdr|tga|dds|tif|tiff|bmp))"', re.I)
MDL_IMPORT = re.compile(r'(?:import|using)\s+((?:\.\.?::)[\w:]+?)(?:::\*|\s+import|\s*;)')


def key_of(url):
    return urllib.parse.unquote(url[len(BUCKET):]) if url.startswith(BUCKET) else None


def resolve(base_url, path):
    """Absolute URL of `path` as written in the file at base_url, or None if it does not point into the bucket."""
    if not path or "<UDIM>" in path:
        return None
    if path.startswith(("http://", "https://")):
        u = path.replace("http://", "https://", 1)
    elif "://" in path:                                     # omniverse://, file:// ...: not on the public bucket
        return None
    else:
        u = urllib.parse.urljoin(base_url, urllib.parse.quote(path.replace("\\", "/")))
    return u if u.startswith(BUCKET) else None


def main():
    root_url = sys.argv[1]
    mirror = sys.argv[2]
    assert root_url.startswith(BUCKET), f"only {BUCKET} is supported"
    seen, todo, missing, outside, nbytes = set(), [root_url], {}, set(), 0

    def local(url):
        return os.path.join(mirror, key_of(url))

    def fetch(url):
        p = local(url)
        if os.path.exists(p):
            return url, 0, None
        os.makedirs(os.path.dirname(p), exist_ok=True)
        try:
            with urllib.request.urlopen(url, timeout=120) as r, open(p + ".part", "wb") as f:
                n = 0
                while True:
                    b = r.read(1 << 20)
                    if not b:
                        break
                    f.write(b); n += len(b)
            os.replace(p + ".part", p)
            return url, n, None
        except urllib.error.HTTPError as e:
            return url, 0, f"HTTP {e.code}"
        except Exception as e:                              # network errors: reported, the next run retries
            return url, 0, repr(e)

    def deps(url):
        """Paths referenced by the downloaded file at url."""
        p = local(url)
        out = []
        low = p.lower()
        if low.endswith(LAYER_EXT):
            subs, refs, pays = UsdUtils.ExtractExternalReferences(p)
            out += list(subs) + list(refs) + list(pays)
            layer = Sdf.Layer.FindOrOpen(p)
            if layer is not None:                           # asset-valued attributes and metadata ExtractExternalReferences may not list
                def visit(path):
                    spec = layer.GetObjectAtPath(path)
                    if isinstance(spec, Sdf.AttributeSpec):
                        v = spec.default
                        vals = list(v) if isinstance(v, (list, tuple)) or type(v).__name__.endswith("Array") else [v]
                        out.extend(x.path for x in vals if isinstance(x, Sdf.AssetPath))
                        for t in spec.GetInfo("timeSamples").values() if spec.HasInfo("timeSamples") else []:
                            if isinstance(t, Sdf.AssetPath):
                                out.append(t.path)
                layer.Traverse(Sdf.Path.absoluteRootPath, visit)
        elif low.endswith(".mdl"):
            text = open(p, errors="replace").read()
            out += MDL_TEX.findall(text)
            for m in MDL_IMPORT.findall(text):              # .::name / ..::dir::name -> relative module file
                parts = m.split("::")
                rel = "/".join(("." if parts[0] == "." else "..") if i == 0 else s for i, s in enumerate(parts))
                out.append(rel + ".mdl")
        return out

    with cf.ThreadPoolExecutor(16) as ex:
        while todo:
            batch = [u for u in dict.fromkeys(todo) if u not in seen]
            todo = []
            seen.update(batch)
            for url, n, err in ex.map(fetch, batch):
                nbytes += n
                if err:
                    missing[key_of(url)] = err
                    continue
                try:
                    for d in deps(url):
                        u = resolve(url, d)
                        if u is None:
                            if d and "<UDIM>" not in d:
                                outside.add(d)
                        elif u not in seen:
                            todo.append(u)
                except Exception as e:
                    missing[key_of(url)] = f"unreadable: {e!r}"
            print(f"fetch: {len(seen)} files seen, {nbytes / 1e6:.0f} MB downloaded this run, {len(missing)} missing", flush=True)

    files = sorted(key_of(u) for u in seen if key_of(u) not in missing)
    size = sum(os.path.getsize(os.path.join(mirror, k)) for k in files)
    report = {"root": key_of(root_url), "files": len(files), "bytes": size, "missing": missing, "outside_bucket": sorted(outside)}
    rp = local(root_url) + ".fetch.json"
    json.dump({**report, "file_list": files}, open(rp, "w"), indent=1)
    print(f"fetch: done. {len(files)} files, {size / 1e9:.2f} GB in {mirror}; {len(missing)} missing, {len(outside)} paths outside the bucket (see {rp})")
    print(f"fetch: local root layer: {local(root_url)}")


if __name__ == "__main__":
    main()
