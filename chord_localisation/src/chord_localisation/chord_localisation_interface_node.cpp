// Copyright 2026 Alexandros Filotheou
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in all
// copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.

#include <exception>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "chord_localisation/chord_localisation_interface.hpp"

/** @brief Runs the node on a multi-threaded executor, and ends with 1 when the
 * node refuses to start. */
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  try
  {
    rclcpp::executors::MultiThreadedExecutor executor;
    const auto node = std::make_shared<chord_localisation::Interface>();
    executor.add_node(node);
    executor.spin();
  }
  catch (const std::exception& problem)
  {
    RCLCPP_FATAL(rclcpp::get_logger("chord_localisation"), "%s",
      problem.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
