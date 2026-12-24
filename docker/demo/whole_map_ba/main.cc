// "Reconstruction -> Bundle adjustment" of the GUI (README, "Refining registration") from the command line.
// `colmap bundle_adjuster` cannot do this: it does not accept Mapper.lidar_pointcloud_path.
#include <cstdlib>

#include "base/reconstruction.h"
#include "controllers/bundle_adjustment.h"
#include "util/logging.h"
#include "util/option_manager.h"

int main(int argc, char** argv) {
  colmap::InitializeGlog(argv);
  std::string input_path;
  std::string output_path;
  colmap::OptionManager options;
  options.AddRequiredOption("input_path", &input_path);
  options.AddRequiredOption("output_path", &output_path);
  options.AddMapperOptions();
  options.AddBundleAdjustmentOptions();
  options.Parse(argc, argv);

  colmap::Reconstruction reconstruction;
  reconstruction.Read(input_path);
  colmap::BundleAdjustmentController controller(options, &reconstruction);
  controller.Start();
  controller.Wait();
  reconstruction.Write(output_path);
  return EXIT_SUCCESS;
}
