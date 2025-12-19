// Copyright 2019-2021 The MathWorks, Inc.
// Common copy functions for custom_pkg/encoder_estimate
#include "boost/date_time.hpp"
#include "boost/shared_array.hpp"
#ifdef _MSC_VER
#pragma warning(push)
#pragma warning(disable : 4244)
#pragma warning(disable : 4265)
#pragma warning(disable : 4458)
#pragma warning(disable : 4100)
#pragma warning(disable : 4127)
#pragma warning(disable : 4267)
#pragma warning(disable : 4068)
#pragma warning(disable : 4245)
#else
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wunused-local-typedefs"
#pragma GCC diagnostic ignored "-Wredundant-decls"
#pragma GCC diagnostic ignored "-Wnon-virtual-dtor"
#pragma GCC diagnostic ignored "-Wdelete-non-virtual-dtor"
#pragma GCC diagnostic ignored "-Wunused-parameter"
#pragma GCC diagnostic ignored "-Wunused-variable"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
#endif //_MSC_VER
#include "ros/ros.h"
#include "custom_pkg/encoder_estimate.h"
#include "visibility_control.h"
#include "MATLABROSMsgInterface.hpp"
#include "ROSPubSubTemplates.hpp"
class CUSTOM_PKG_EXPORT custom_pkg_msg_encoder_estimate_common : public MATLABROSMsgInterface<custom_pkg::encoder_estimate> {
  public:
    virtual ~custom_pkg_msg_encoder_estimate_common(){}
    virtual void copy_from_struct(custom_pkg::encoder_estimate* msg, const matlab::data::Struct& arr, MultiLibLoader loader); 
    //----------------------------------------------------------------------------
    virtual MDArray_T get_arr(MDFactory_T& factory, const custom_pkg::encoder_estimate* msg, MultiLibLoader loader, size_t size = 1);
};
  void custom_pkg_msg_encoder_estimate_common::copy_from_struct(custom_pkg::encoder_estimate* msg, const matlab::data::Struct& arr,
               MultiLibLoader loader) {
    try {
        //velocity
        const matlab::data::TypedArray<float> velocity_arr = arr["Velocity"];
        msg->velocity = velocity_arr[0];
    } catch (matlab::data::InvalidFieldNameException&) {
        throw std::invalid_argument("Field 'Velocity' is missing.");
    } catch (matlab::Exception&) {
        throw std::invalid_argument("Field 'Velocity' is wrong type; expected a single.");
    }
    try {
        //acceleration
        const matlab::data::TypedArray<float> acceleration_arr = arr["Acceleration"];
        msg->acceleration = acceleration_arr[0];
    } catch (matlab::data::InvalidFieldNameException&) {
        throw std::invalid_argument("Field 'Acceleration' is missing.");
    } catch (matlab::Exception&) {
        throw std::invalid_argument("Field 'Acceleration' is wrong type; expected a single.");
    }
  }
  //----------------------------------------------------------------------------
  MDArray_T custom_pkg_msg_encoder_estimate_common::get_arr(MDFactory_T& factory, const custom_pkg::encoder_estimate* msg,
       MultiLibLoader loader, size_t size) {
    auto outArray = factory.createStructArray({size,1},{"MessageType","Velocity","Acceleration"});
    for(size_t ctr = 0; ctr < size; ctr++){
    outArray[ctr]["MessageType"] = factory.createCharArray("custom_pkg/encoder_estimate");
    // velocity
    auto currentElement_velocity = (msg + ctr)->velocity;
    outArray[ctr]["Velocity"] = factory.createScalar(currentElement_velocity);
    // acceleration
    auto currentElement_acceleration = (msg + ctr)->acceleration;
    outArray[ctr]["Acceleration"] = factory.createScalar(currentElement_acceleration);
    }
    return std::move(outArray);
  } 
class CUSTOM_PKG_EXPORT custom_pkg_encoder_estimate_message : public ROSMsgElementInterfaceFactory {
  public:
    virtual ~custom_pkg_encoder_estimate_message(){}
    virtual std::shared_ptr<MATLABPublisherInterface> generatePublisherInterface(ElementType type);
    virtual std::shared_ptr<MATLABSubscriberInterface> generateSubscriberInterface(ElementType type);
    virtual std::shared_ptr<MATLABRosbagWriterInterface> generateRosbagWriterInterface(ElementType type);
};  
  std::shared_ptr<MATLABPublisherInterface> 
          custom_pkg_encoder_estimate_message::generatePublisherInterface(ElementType type){
    if(type != eMessage){
        throw std::invalid_argument("Wrong input, Expected eMessage");
    }
    return std::make_shared<ROSPublisherImpl<custom_pkg::encoder_estimate,custom_pkg_msg_encoder_estimate_common>>();
  }
  std::shared_ptr<MATLABSubscriberInterface> 
         custom_pkg_encoder_estimate_message::generateSubscriberInterface(ElementType type){
    if(type != eMessage){
        throw std::invalid_argument("Wrong input, Expected eMessage");
    }
    return std::make_shared<ROSSubscriberImpl<custom_pkg::encoder_estimate,custom_pkg::encoder_estimate::ConstPtr,custom_pkg_msg_encoder_estimate_common>>();
  }
#include "ROSbagTemplates.hpp" 
  std::shared_ptr<MATLABRosbagWriterInterface>
         custom_pkg_encoder_estimate_message::generateRosbagWriterInterface(ElementType type){
    if(type != eMessage){
        throw std::invalid_argument("Wrong input, Expected eMessage");
    }
    return std::make_shared<ROSBagWriterImpl<custom_pkg::encoder_estimate,custom_pkg_msg_encoder_estimate_common>>();
  }
#include "register_macro.hpp"
// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
CLASS_LOADER_REGISTER_CLASS(custom_pkg_msg_encoder_estimate_common, MATLABROSMsgInterface<custom_pkg::encoder_estimate>)
CLASS_LOADER_REGISTER_CLASS(custom_pkg_encoder_estimate_message, ROSMsgElementInterfaceFactory)
#ifdef _MSC_VER
#pragma warning(pop)
#else
#pragma GCC diagnostic pop
#endif //_MSC_VER
//gen-1