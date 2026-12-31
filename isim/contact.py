"""Obstacle forces on HR705, in world coordinates. GUI and bridge share one latch."""
import numpy as np
import mujoco as mj


class Collision:
    def __init__(self, model):
        self.obstacles = {i for i in range(model.ngeom)
                          if model.geom(i).name.startswith("epc_obstacle")}
        self.event = 0
        self.reset()

    def reset(self):
        self.pending = False
        self.active = set()
        self.peak = 0.
        self.points = []
        self.force = np.zeros(3)
        self.last_hit = None

    def sample(self, model, data):
        self.force.fill(0.)
        self.points = []
        pairs = set()
        for i in range(data.ncon):
            contact = data.contact[i]
            g1,g2 = map(int,contact.geom)
            if (g1 in self.obstacles)==(g2 in self.obstacles):
                continue
            obstacle,robot = (g1,g2) if g1 in self.obstacles else (g2,g1)
            local = np.zeros(6)
            mj.mj_contactForce(model,data,i,local)
            if local[0]<=0:
                continue
            # mj_contactForce returns the wrench on geom2, expressed in the contact frame.
            force = contact.frame.reshape(3,3).T @ local[:3]
            if robot==g1:
                force *= -1
            self.force += force
            body = model.body(model.geom_bodyid[robot]).name
            pairs.add((body,obstacle))
            self.points.append(dict(link=body,obstacle=model.geom(obstacle).name,
                                    xyz_m=contact.pos.tolist(),force_N=force.tolist(),
                                    normal_N=float(local[0])))
        if pairs-self.active:
            self.event += 1
            self.pending = True
            self.peak = 0.
            self.last_hit = dict(event=self.event,sim_s=data.time,points=self.points,
                                 force_N=self.force.tolist(),resultant_N=self.magnitude)
        self.peak = max(self.peak,self.magnitude)
        self.active = pairs

    @property
    def magnitude(self):
        return float(np.linalg.norm(self.force))

    def feedback(self):
        return dict(pending=self.pending,event=self.event,contacts=self.points,
                    force_N=self.force.tolist(),resultant_N=self.magnitude,
                    peak_N=self.peak,last_hit=self.last_hit)
