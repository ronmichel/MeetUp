import importlib.util
import sys
import unittest
import random
import math
from pathlib import Path
from heapq import heappush, heappop

import test_tiles  # load the dependency-free package fixture
from tile_test import routing as r


def graph(nodes,pairs):
    return r.Graph(nodes,[r.Edge(a,b,r.distance(nodes[a],nodes[b]),*flags) for a,b,*flags in pairs])


def reference(g,points):
    g,starts,offsets=r.snap(g,points,100)
    adj={n:[] for n in g.nodes}
    for e in g.edges:
        if e.forward: adj[e.u].append((e.v,e.length))
        if e.backward: adj[e.v].append((e.u,e.length))
    ds=[]
    for s,o in zip(starts,offsets):
        d={s:o}; h=[(o,s)]
        while h:
            cost,u=heappop(h)
            if cost!=d[u]: continue
            for v,w in adj[u]:
                if cost+w<d.get(v,math.inf): d[v]=cost+w; heappush(h,(cost+w,v))
        ds.append(d)
    best=min((max(d.get(u,math.inf) for d in ds) for u in g.nodes),default=math.inf)
    # Independent sampled reference: 1001 points per edge.
    for e in g.edges:
        for j in range(1001):
            x=e.length*j/1000
            value=max(min(d.get(e.u,math.inf)+x if e.forward else math.inf,d.get(e.v,math.inf)+e.length-x if e.backward else math.inf) for d in ds)
            best=min(best,value)
    return best, max(e.length for e in g.edges)/1000


class Tests(unittest.TestCase):

    def test_debug_stages(self):
        g=graph({1:(0,0),2:(0,.004)},[(1,2)])
        with self.assertLogs(r.__name__+'.detail',level='DEBUG') as captured:
            out=r.solve(g,[(0,0),(0,.001),(0,.004)], speeds=(1.,)*len([(0,0),(0,.001),(0,.004)]))
        self.assertIsNotNone(out)
        for stage in ('SNAP begin','DIJKSTRA begin','DIJKSTRA complete','EDGE optimization begin','EDGE complete','SOLVE complete'):
            self.assertTrue(any(stage in line for line in captured.output),stage)

    def test_mid_edge(self):
        n={1:(0,0),2:(0,.004)}; g=graph(n,[(1,2)])
        out=r.solve(g,[n[1],(0,.001),n[2]], speeds=(1.,)*len([n[1],(0,.001),n[2]]))
        self.assertAlmostEqual(out['longitude'],.002,places=8)
        self.assertAlmostEqual(out['distance_m'],r.distance(n[1],n[2])/2,places=6)
    def test_three_same(self):
        g=graph({1:(0,0),2:(0,.004)},[(1,2)])
        out=r.solve(g,[(0,.001)]*3, speeds=(1.,)*len([(0,.001)]*3))
        self.assertAlmostEqual(out['distance_m'],0)
    def test_disconnected(self):
        n={1:(0,0),2:(0,.001),3:(.01,0),4:(.01,.001)}
        self.assertIsNone(r.solve(graph(n,[(1,2),(3,4)]),[n[1],n[2],n[3]], speeds=(1.,)*len([n[1],n[2],n[3]])))
    def test_oneway(self):
        n={1:(0,0),2:(0,.004)}; g=graph(n,[(1,2,True,False)])
        out=r.solve(g,[n[1],(0,.001),n[2]], speeds=(1.,)*len([n[1],(0,.001),n[2]]))
        self.assertAlmostEqual(out['longitude'],.004)
    def test_off_shortest_pair_route(self):
        n={1:(0,0),2:(0,.002),3:(.002,.001),4:(.001,.001)}
        g=graph(n,[(1,2),(1,4),(2,4),(3,4)])
        out=r.solve(g,[n[1],n[2],n[3]], speeds=(1.,)*len([n[1],n[2],n[3]]))
        self.assertGreater(out['latitude'],0)
        self.assertLess(out['distance_m'],r.distance(n[1],n[2])+r.distance(n[3],n[4]))
    def test_snap_limit(self):
        n={1:(0,0),2:(0,.004)}
        with self.assertRaises(ValueError): r.solve(graph(n,[(1,2)]),[n[1],n[2],(.01,0)],100, speeds=(1.,)*len([n[1],n[2],(.01,0)]))
    def test_osm_access_and_bridge_topology(self):
        els=[{'type':'node','id':i,'lat':0,'lon':i*.001} for i in range(1,6)]
        els += [{'type':'way','id':10,'nodes':[1,2],'tags':{'highway':'footway'}},{'type':'way','id':11,'nodes':[2,3],'tags':{'highway':'residential','foot':'no'}},{'type':'way','id':12,'nodes':[3,4],'tags':{'highway':'service','access':'private','foot':'yes','oneway:foot':'yes'}},{'type':'way','id':13,'nodes':[4,5],'tags':{'highway':'motorway'}}]
        g=r.from_osm({'elements':els}); self.assertEqual(len(g.edges),2); self.assertFalse(g.edges[1].backward)
    def test_random_against_sampled_reference(self):
        rng=random.Random(2026)
        for _ in range(45):
            n={i:(.001*(i//3),.001*(i%3)) for i in range(9)}
            pairs=[(i,j,rng.choice([True,True,False]),True) for i in range(9) for j in range(i+1,9) if (abs(i-j)==3 or (i//3==j//3 and j-i==1)) and rng.random()<.85]
            if not pairs: continue
            g=graph(n,pairs); points=[n[i] for i in rng.sample(sorted({i for p in pairs for i in p[:2]}),3)]
            out=r.solve(g,points, speeds=(1.,)*len(points)); brute,err=reference(g,points)
            if math.isinf(brute): self.assertIsNone(out)
            else:
                self.assertIsNotNone(out)
                self.assertLessEqual(out['distance_m'],brute+1e-6)
                self.assertLessEqual(brute-out['distance_m'],err+1e-6)
                self.assertAlmostEqual(max(out['individual_m']),out['distance_m'],places=6)

if __name__=='__main__': unittest.main()
