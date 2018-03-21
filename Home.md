# How to Get and Handle Data from OpenNI2 Device

## Overview
![Pipeline overview diagram](https://github.com/ycjungSubhuman/telef/blob/master/docs/telef_overview.png)


The basic flow goes like the code below

```c++
#include <iostream>
#include <pcl/io/openni2_grabber.h>
#include <memory>

#include "io/device.h"
#include "io/channel.h"
#include "io/pipe.h"
#include "cloud/cloud_pipe.h"
#include "type.h"

using namespace pcl;
using namespace telef::io;
using namespace telef::types;
using namespace telef::cloud;

/**
 * Continuously get frames of point cloud and image.
 *
 * Prints size of pointcloud and size of the image on every frame received
 * Remove all points that have NaN Position on Receive.
 * You can check this by watching varying number of pointcloud size
 */

int main(int ac, char* av[]) 
{
    pcl::io::OpenNI2Grabber::Mode depth_mode = pcl::io::OpenNI2Grabber::OpenNI_Default_Mode;
    pcl::io::OpenNI2Grabber::Mode image_mode = pcl::io::OpenNI2Grabber::OpenNI_Default_Mode;

    // Grabber is an pcl object that gets data stream from an extrenal device and provide it in a callback.
    // In this example, we assume that your device is an OpenNI2 device, like Kinect v1 with libfreenect.
    // '#1' means the first available device. Other args are just default mode.

    // TelefOpenNI2Grabber supports synchronized callback between pointcloud and rgb image. 
    std::unique_ptr<Grabber> grabber {new TelefOpenNI2Grabber("#1", depth_mode, image_mode)};

    // You can modify the data you get from Device using Pipes.
    // Create Pipes and Combine them to build your own pipeline for data.
    auto imagePipe = std::make_shared<IdentityPipe<ImageT>>();
    auto cloudPipe = std::make_shared<IdentityPipe<MappedCloudConstT>>();
    auto cloudPipe2 = std::make_shared<RemoveNaNPoints>();
    auto cloudPipe3 = std::make_shared<IdentityPipe<MappedCloudConstT>>();
    // Create a Combined Pipe
    auto cloudCombinedPipe = cloudPipe
            ->then<MappedCloudConstT>(cloudPipe2)
            ->then<MappedCloudConstT>(cloudPipe3);

    // Create channels with pipes created
    // ImageChannel<ImageT> means it puts ImageT at the end of the pipe 
    //     (it takes ImageT as start of the pipe, declared internally)
    // The reason we are using specific ImageT and CloudConstT is OpenNI2Grabber takes ImageT and CloudConstT callbacks
    // You can implement Channel::onOutData to implement your logic for processing resultant data.
    //    (i.e. writing a file...)
    // DummyImageChannel and DummyCloudChannel just prints the size of data
    auto imageChannel = std::make_shared<DummyImageChannel<ImageT>>(std::move(imagePipe));
    auto cloudChannel = std::make_shared<DummyCloudChannel<MappedCloudConstT>>(std::move(cloudCombinedPipe));

    // Add Merger and FrontEnd to merge to merge data of two channels into one
    // Frontend will do things with side effect with final output from merger
    // DummyImageCloudMerger just outputs PointCloud and discard Image.
    // DummyCloudFrontEnd just prints the size of the pointcloud.
    auto merger = std::make_shared<DummyMappedImageCloudMerger>();
    auto frontend = std::make_shared<DummyCloudFrontEnd>();

    // Create Device with the channels created
    // ImagePointCloudDevice<CloudOutT, ImageOutT, MergeOutT, MergePipeOutT> means
    // it has CloutOutT as Cloud pipe out and ImageOutT as Image pipe out.
    // Merger for this device will mrege CloudOutT and ImageOutT into MergeOutT.
    // Further process through pipes in Merger will result in final output MergePipeOutT.
    ImagePointCloudDevice<MappedCloudConstT, ImageT, CloudConstT, CloudConstT> device {std::move(grabber)};
    device.addCloudChannel(cloudChannel);
    device.addImageChannel(imageChannel);
    device.addImageCloudMerger(merger);
    device.addFrontEnd(frontend);

    // Run Device loop.
    device.run();

    return 0;
}
```

# Defining your Pipe or Channel

## Defining Pipe
```c++

#include "io/pipe.h"
#include "cloud/cloud_pipe.h"
#include "io/channel.h"
#include "type.h"

using namespace telef::io;
using namespace telef::types;
namespace telef::cloud {
    /** Remove NaN Positioned Points from PointCloud */
    // A pipe that take CloudConstT and outputs CloudConstT
    class RemoveNaNPoints : public Pipe<CloudConstT, CloudConstT> {
    private:
        // You can create your pipe by implementing this virtual method
        boost::shared_ptr<CloudConstT> _processData(boost::shared_ptr<CloudConstT> in) override;
    };
}

namespace telef::cloud {
    boost::shared_ptr<CloudConstT> RemoveNaNPoints::_processData(boost::shared_ptr<CloudConstT> in) {
        auto *out = new CloudT;
        std::vector<int> dummy;
        pcl::removeNaNFromPointCloud(*in, *out, dummy);

        return boost::shared_ptr<CloudConstT>{out};
    }
}
```

## Defining Channel
```c++
   // In case of cloud, inherit CloudChannel.
   // In case of image, inherit ImageChannel.
   template <class OutDataT>
    class DummyCloudChannel : public CloudChannel<OutDataT> {
    public:
        using PipeT = typename CloudChannel<OutDataT>::PipeT;
        explicit DummyCloudChannel(std::shared_ptr<PipeT> pipe)
                : CloudChannel<OutDataT>(std::move(pipe)) {}

    protected:
        // implement onOutData to do something with the output data
        void onOutData(boost::shared_ptr<OutDataT> data) override {
            std::cout << "CloudChannel OnData: " << data->size() << std::endl;
        }
    };

    template <class OutDataT>
    class DummyImageChannel : public ImageChannel<OutDataT> {
    public:
        using PipeT = typename ImageChannel<OutDataT>::PipeT;
        explicit DummyImageChannel(std::shared_ptr<PipeT> pipe) : ImageChannel<OutDataT>(std::move(pipe)) {}
    protected:
        void onOutData(boost::shared_ptr<OutDataT> data) override {
            std::cout << "ImageChannel OnData: ("
                      << data->getWidth()
                      << "/" << data->getHeight()
                      << ")" << std::endl;
        }
    };

```
# Defining your Merger and FrontEnd

## Merger
```c++
/** If all you want is just merging CloudOutT and ImageOutT, derive from SimpleBinaryMerger.
 *  If you want to further process the merged data through Pipe, derive from BinaryMerger
 *  This example shows the former case, which merges PointCloud and Image into PointCloud
 */
    /**
     * Just discard image and select PointCloud. Used for debugging
     */
    class DummyMappedImageCloudMerger : public SimpleMappedImageCloudMerger<CloudConstT> {
    private:
        using OutPtrT = const boost::shared_ptr<CloudConstT>;
        using MappedConstBoostPtrT = boost::shared_ptr<MappedCloudConstT>;
    public:
        OutPtrT merge(const ImagePtrT image, const MappedConstBoostPtrT cloud) override {
            return cloud->first;
        }
};
```

## FrontEnd
```c++
/** Inherit fron FrontEnd */
    class DummyCloudFrontEnd : public FrontEnd<CloudConstT> {
    private:
        using InputPtrT = const CloudConstPtrT;
    public:
        void process(InputPtrT input) override {
            std::cout << "DummyCloudFrontEnd : " << input->size() << std::endl;
        }
    };
```