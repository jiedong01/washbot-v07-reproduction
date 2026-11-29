// Insert a static test fixture and read its actual pose and visuals back from
// Fortress.
#include <chrono>
#include <cstdlib>
#include <google/protobuf/util/json_util.h>
#include <ignition/msgs.hh>
#include <ignition/transport.hh>
#include <iostream>
#include <string>
#include <thread>

namespace msgs = ignition::msgs;
using ignition::transport::Node;
const std::string world = "/world/washbot_site/";

bool readModel(Node &node, const std::string &name, msgs::Model &found) {
  msgs::Empty req;
  msgs::Scene scene;
  bool result = false;
  if (!node.Request(world + "scene/info", req, 4000, scene, result) || !result)
    throw std::runtime_error("No active washbot_site scene provider");
  for (const auto &model : scene.model()) {
    if (model.name() == name) {
      found = model;
      return true;
    }
  }
  return false;
}

template <class Request>
void command(Node &node, const std::string &service, const Request &request) {
  msgs::Boolean reply;
  bool result = false;
  if (!node.Request(world + service, request, 4000, reply, result) || !result ||
      !reply.data())
    throw std::runtime_error("Fortress rejected " + service);
}

int main(int argc, char **argv) {
  try {
    if (argc < 3 || !std::getenv("IGN_PARTITION") ||
        std::string(std::getenv("IGN_PARTITION")).find("washbot_site_") != 0)
      throw std::runtime_error(
          "Use the vehicle fixture in the local site-lab partition");
    const std::string op(argv[1]), name(argv[2]);
    if (name != "site_parked_vehicle" && name != "site_obstruction")
      throw std::runtime_error(
          "Expected one of the two experiment fixture names");
    Node node;
    msgs::Model model;
    bool present = readModel(node, name, model);
    if (op == "put" && argc == 4 && !present) {
      msgs::EntityFactory factory;
      factory.set_sdf_filename(argv[3]);
      factory.set_name(name);
      factory.set_allow_renaming(false);
      command(node, "create", factory);
    } else if (op == "remove" && present) {
      msgs::Entity entity;
      entity.set_name(name);
      entity.set_type(msgs::Entity::MODEL);
      command(node, "remove", entity);
    } else if (op == "remove" && !present) {
      return 0;
    } else if (op != "read" || !present) {
      throw std::runtime_error("Unexpected fixture state for " + op + ": " +
                               name);
    }
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(4);
    do {
      present = readModel(node, name, model);
      if ((op == "remove") != present) {
        if (present) {
          std::string json;
          auto status =
              google::protobuf::util::MessageToJsonString(model, &json);
          if (!status.ok())
            throw std::runtime_error("Cannot encode model evidence");
          std::cout << json << '\n';
        }
        return 0;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
    } while (std::chrono::steady_clock::now() < end);
    throw std::runtime_error("Fixture change failed to appear in scene/info");
  } catch (const std::exception &ex) {
    std::cerr << ex.what() << '\n';
    return 1;
  }
}
