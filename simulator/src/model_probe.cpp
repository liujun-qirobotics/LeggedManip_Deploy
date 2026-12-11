#include <mujoco/mujoco.h>
#include <cstdio>
int main(int argc, char** argv) {
  if (argc != 2) { std::fprintf(stderr, "Usage: %s MODEL.xml\n", argv[0]); return 2; }
  char error[2048]{};
  mjModel* model = mj_loadXML(argv[1], nullptr, error, sizeof(error));
  if (!model) { std::fprintf(stderr, "Model load failed: %s\n", error); return 1; }
  mjData* data = mj_makeData(model);
  if (!data) { mj_deleteModel(model); std::fprintf(stderr, "Data allocation failed\n"); return 1; }
  mj_step(model, data);
  std::printf("MuJoCo %s: nq=%d nv=%d nu=%d timestep=%g time=%g\n", mj_versionString(), model->nq, model->nv, model->nu, model->opt.timestep, data->time);
  mj_deleteData(data); mj_deleteModel(model);
  return 0;
}
