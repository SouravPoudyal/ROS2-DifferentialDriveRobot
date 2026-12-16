#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection2_d.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>
#include <vision_msgs/msg/object_hypothesis_with_pose.hpp>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/dnn.hpp>
#include <opencv2/opencv.hpp>
#include <onnxruntime_cxx_api.h>

static const std::vector<std::string> COCO_CLASSES = {
  "person","bicycle","car","motorcycle","airplane","bus","train","truck","boat","traffic light",
  "fire hydrant","stop sign","parking meter","bench","bird","cat","dog","horse","sheep","cow",
  "elephant","bear","zebra","giraffe","backpack","umbrella","handbag","tie","suitcase","frisbee",
  "skis","snowboard","sports ball","kite","baseball bat","baseball glove","skateboard","surfboard",
  "tennis racket","bottle","wine glass","cup","fork","knife","spoon","bowl","banana","apple",
  "sandwich","orange","broccoli","carrot","hot dog","pizza","donut","cake","chair","couch",
  "potted plant","bed","dining table","toilet","tv","laptop","mouse","remote","keyboard",
  "cell phone","microwave","oven","toaster","sink","refrigerator","book","clock","vase",
  "scissors","teddy bear","hair drier","toothbrush"
};

class YoloOnnxRuntimeNode : public rclcpp::Node
{
public:
  YoloOnnxRuntimeNode()
  : Node("yolo_opencv_dnn_node"),
    env_(ORT_LOGGING_LEVEL_WARNING, "yolo_onnxruntime")
  {
    const std::string image_topic =
      declare_parameter<std::string>("image_topic", "/camera/image_raw");
    const std::string model_path =
      declare_parameter<std::string>("model_path", "");
    input_size_ = declare_parameter<int>("imgsz", 640);
    conf_thresh_ = static_cast<float>(declare_parameter<double>("conf_threshold", 0.35));
    nms_thresh_ = static_cast<float>(declare_parameter<double>("nms_threshold", 0.45));
    const int num_threads = declare_parameter<int>("num_threads", 0);

    if (model_path.empty()) {
      RCLCPP_FATAL(get_logger(), "Parameter 'model_path' must point to a .onnx file.");
      throw std::runtime_error("Missing model_path");
    }

    Ort::SessionOptions opts;
    opts.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
    if (num_threads > 0) {
      opts.SetIntraOpNumThreads(num_threads);
    }

    session_ = std::make_unique<Ort::Session>(env_, model_path.c_str(), opts);

    Ort::AllocatorWithDefaultOptions allocator;
    input_name_ = session_->GetInputNameAllocated(0, allocator).get();
    output_name_ = session_->GetOutputNameAllocated(0, allocator).get();

    RCLCPP_INFO(
      get_logger(), "Loaded ONNX Runtime model '%s' (imgsz=%d, threads=%d, in='%s', out='%s')",
      model_path.c_str(), input_size_, num_threads, input_name_.c_str(), output_name_.c_str());

    det_pub_ = create_publisher<vision_msgs::msg::Detection2DArray>("/vision/detections_2d", 10);
    img_pub_ = create_publisher<sensor_msgs::msg::Image>("/vision/detections_image", 10);

    sub_ = create_subscription<sensor_msgs::msg::Image>(
      image_topic, rclcpp::SensorDataQoS(),
      std::bind(&YoloOnnxRuntimeNode::imageCallback, this, std::placeholders::_1));
  }

private:
  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    cv_bridge::CvImagePtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception & ex) {
      RCLCPP_ERROR(get_logger(), "cv_bridge error: %s", ex.what());
      return;
    }

    const cv::Mat & frame = cv_ptr->image;

    // Pad to square and build contiguous NCHW float32 blob in [0, 1]
    const int max_dim = std::max(frame.cols, frame.rows);
    cv::Mat square = cv::Mat::zeros(max_dim, max_dim, CV_8UC3);
    frame.copyTo(square(cv::Rect(0, 0, frame.cols, frame.rows)));
    const float scale = static_cast<float>(max_dim) / static_cast<float>(input_size_);

    cv::Mat blob = cv::dnn::blobFromImage(
      square, 1.0 / 255.0, cv::Size(input_size_, input_size_),
      cv::Scalar(), true, false);

    std::array<int64_t, 4> input_shape{1, 3, input_size_, input_size_};
    Ort::MemoryInfo mem_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
      mem_info, blob.ptr<float>(), blob.total(), input_shape.data(), input_shape.size());

    const char * input_names[] = {input_name_.c_str()};
    const char * output_names[] = {output_name_.c_str()};

    const auto t0 = std::chrono::steady_clock::now();
    auto outputs = session_->Run(
      Ort::RunOptions{nullptr}, input_names, &input_tensor, 1, output_names, 1);
    const double infer_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - t0).count();

    auto out_shape = outputs[0].GetTensorTypeAndShapeInfo().GetShape();
    const int channels = static_cast<int>(out_shape[1]);
    const int num_boxes = static_cast<int>(out_shape[2]);
    float * raw_ptr = outputs[0].GetTensorMutableData<float>();

    cv::Mat det_mat(channels, num_boxes, CV_32F, raw_ptr);
    cv::Mat det_t;
    cv::transpose(det_mat, det_t);

    std::vector<cv::Rect> boxes;
    std::vector<float> confidences;
    std::vector<int> class_ids;

    for (int i = 0; i < det_t.rows; ++i) {
      const float * row = det_t.ptr<float>(i);
      cv::Mat scores(1, channels - 4, CV_32F, const_cast<float *>(row + 4));
      cv::Point class_id_pt;
      double max_score = 0.0;
      cv::minMaxLoc(scores, nullptr, &max_score, nullptr, &class_id_pt);

      if (max_score >= conf_thresh_) {
        const float cx = row[0] * scale;
        const float cy = row[1] * scale;
        const float w = row[2] * scale;
        const float h = row[3] * scale;
        const int left = static_cast<int>(std::round(cx - 0.5f * w));
        const int top = static_cast<int>(std::round(cy - 0.5f * h));

        boxes.emplace_back(left, top, static_cast<int>(w), static_cast<int>(h));
        confidences.push_back(static_cast<float>(max_score));
        class_ids.push_back(class_id_pt.x);
      }
    }

    std::vector<int> keep;
    cv::dnn::NMSBoxes(boxes, confidences, conf_thresh_, nms_thresh_, keep);

    vision_msgs::msg::Detection2DArray det_array;
    det_array.header = msg->header;

    cv::Mat annotated = frame.clone();
    for (int idx : keep) {
      const cv::Rect & b = boxes[idx];
      const int cid = class_ids[idx];
      const std::string label =
        (cid >= 0 && cid < static_cast<int>(COCO_CLASSES.size()))
          ? COCO_CLASSES[cid] : std::to_string(cid);

      vision_msgs::msg::Detection2D det;
      det.header = msg->header;
      det.bbox.center.position.x = b.x + b.width * 0.5;
      det.bbox.center.position.y = b.y + b.height * 0.5;
      det.bbox.size_x = b.width;
      det.bbox.size_y = b.height;

      vision_msgs::msg::ObjectHypothesisWithPose hyp;
      hyp.hypothesis.class_id = label;
      hyp.hypothesis.score = confidences[idx];
      det.results.push_back(hyp);
      det_array.detections.push_back(det);

      cv::rectangle(annotated, b, cv::Scalar(255, 180, 0), 2);
      cv::putText(
        annotated, label + " " + cv::format("%.2f", confidences[idx]),
        cv::Point(b.x, std::max(15, b.y - 6)),
        cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(255, 180, 0), 2);
    }

    cv::putText(
      annotated,
      cv::format("ONNX Runtime C++: %.1f ms | dets: %zu", infer_ms, det_array.detections.size()),
      cv::Point(10, 25), cv::FONT_HERSHEY_SIMPLEX, 0.6, cv::Scalar(0, 255, 255), 2);

    det_pub_->publish(det_array);
    auto out_msg = cv_bridge::CvImage(msg->header, "bgr8", annotated).toImageMsg();
    img_pub_->publish(*out_msg);

    if (++frame_count_ % 20 == 0) {
      RCLCPP_INFO(
        get_logger(), "[ONNX Runtime C++] infer=%.1f ms | dets=%zu",
        infer_ms, det_array.detections.size());
    }
  }

  Ort::Env env_;
  std::unique_ptr<Ort::Session> session_;
  std::string input_name_;
  std::string output_name_;

  int input_size_{640};
  float conf_thresh_{0.35f};
  float nms_thresh_{0.45f};
  size_t frame_count_{0};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr det_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr img_pub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<YoloOnnxRuntimeNode>());
  rclcpp::shutdown();
  return 0;
}
