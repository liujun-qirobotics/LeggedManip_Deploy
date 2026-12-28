#pragma once
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>
#include <array>
#include <cmath>

// Observation only. Never feed object poses or contact state into the skill.
class FingerContacts {
  struct Object {
    const char* name;
    int body = -1;
    int touching = 0;
    double reference[3]{};
    double until = -1, next = 0;
  };
  std::array<Object,3> objects{{{"Apple_01"}, {"Banana_01"}, {"Can_01"}}};
  int fingers[2];
public:
  explicit FingerContacts(const mjModel* m) {
    fingers[0] = mj_name2id(m, mjOBJ_BODY, "link7");
    fingers[1] = mj_name2id(m, mjOBJ_BODY, "link8");
    for (auto& o : objects) o.body = mj_name2id(m, mjOBJ_BODY, o.name);
  }

  void sample(const mjModel* m, const mjData* d, const rclcpp::Logger& logger, double goal) {
    for (auto& o : objects) {
      if (o.body < 0) continue;
      const auto* p = d->xpos + 3*o.body;
      int mask = 0;
      for (int k=0; k<d->ncon; ++k) {
        const auto& c = d->contact[k];
        if (c.efc_address < 0 || c.geom[0]<0 || c.geom[1]<0) continue;
        int a=m->geom_bodyid[c.geom[0]], b=m->geom_bodyid[c.geom[1]];
        if (a!=o.body && b!=o.body) continue;
        int other = a==o.body ? b : a;
        for (int i=0; i<2; ++i) {
          int bit=1<<i;
          if (other!=fingers[i] || (mask&bit)) continue;
          mask |= bit;
          if (o.until < d->time) {
            for (int j=0; j<3; ++j) o.reference[j]=p[j];
            o.next = d->time;
          }
          o.until = d->time+2.;
          if (!(o.touching&bit))
            RCLCPP_INFO(logger, "CONTACT %s finger=%d sim=%.3f point_m=[%.4f,%.4f,%.4f] object_m=[%.4f,%.4f,%.4f] goal=%s",
                        o.name,i+1,d->time,c.pos[0],c.pos[1],c.pos[2],p[0],p[1],p[2],goal>0?"open":"close");
        }
      }
      if (d->time<=o.until && (mask!=o.touching || d->time>=o.next)) {
        RCLCPP_INFO(logger,"DISPLACEMENT %s sim=%.3f fingers_mask=%d delta_mm=[%.1f,%.1f,%.1f]",
                    o.name,d->time,mask,1000*(p[0]-o.reference[0]),1000*(p[1]-o.reference[1]),1000*(p[2]-o.reference[2]));
        o.next=d->time+.2;
      }
      o.touching=mask;
    }
  }
};
