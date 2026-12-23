import sys, h5py, numpy as np
np.set_printoptions(precision=4, suppress=True, linewidth=160, threshold=40)
def show(name, o):
    ind = "  " * name.count("/")
    if isinstance(o, h5py.Dataset):
        print(f"{ind}{name}  shape={o.shape} dtype={o.dtype} chunks={o.chunks} compression={o.compression}")
        try:
            a = o[()]
            if a.dtype.kind in "fiu" and a.size:
                print(f"{ind}   min={np.nanmin(a):.6g} max={np.nanmax(a):.6g} mean={np.nanmean(a):.6g} nan={int(np.isnan(a).sum()) if a.dtype.kind=='f' else 0}")
            elif a.dtype.kind == "c" and a.size:
                print(f"{ind}   |.| min={np.abs(a).min():.6g} max={np.abs(a).max():.6g}")
            print(f"{ind}   head={np.asarray(a).ravel()[:8]}")
        except Exception as e:
            print(ind, "ERR", e)
    else:
        print(f"{ind}{name}/  (group)")
    for k, v in o.attrs.items():
        print(f"{ind}   @{k} = {v!r}"[:400])
with h5py.File(sys.argv[1], "r") as f:
    for k, v in f.attrs.items():
        print(f"@{k} = {v!r}"[:400])
    f.visititems(show)
