import geo, base, sys
from shapely.geometry import Polygon, box
from shapely.ops import unary_union
degs = list(range(-2, 31))
P, up, lo, K, M = base.full_model(degs)
U = [geo.sc(p) for p in up]; L = [geo.sc(p) for p in lo]
foil = Polygon(U + L[::-1][1:-1]).buffer(0)
inner = foil.buffer(-geo.T_COVER)
xs = M['xs'] / geo.S
covers = foil.difference(inner).intersection(box(geo.X_REAR_SPAR, -100, xs - 9.9, 100))
lapU = geo.poly(M['lapU']); lapL = geo.poly(M['lapL'])
fixed = unary_union([covers, lapU, lapL])
def run(verbose=True):
    worst = {}
    for pz in M['poses']:
        d = pz['deg']; J = geo.joints(float(d))
        belt = unary_union([geo.poly(pz['carbonU']), geo.poly(pz['carbonL']), geo.poly(pz['rubber'])])
        tail = geo.poly(pz['tail'])
        obs = unary_union([belt, fixed])
        items = {n: geo.link_poly(n, J, holes=False) for n in ('AB', 'L3', 'L4', 'CD')}
        items['BAR'] = geo.bar_rect(J); items['LUGA'] = geo.luga_poly(J)
        for n, g in items.items():
            c = g.distance(obs)
            if n != 'L4': c = min(c, g.distance(tail))
            if n not in worst or c < worst[n][0]: worst[n] = (round(c, 2), d)
    if verbose:
        for k, v in worst.items(): print(k, v)
    return worst
if __name__ == '__main__':
    run()
