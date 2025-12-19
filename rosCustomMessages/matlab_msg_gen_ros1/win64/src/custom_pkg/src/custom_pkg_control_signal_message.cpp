// Copyright 2019-2021 The MathWorks, Inc.
// Common copy functions for custom_pkg/control_signal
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
#include "custom_pkg/control_signal.h"
#include "visibility_control.h"
#include "MATLABROSMsgInterface.hpp"
#include "ROSPubSubTemplates.hpp"
class CUSTOM_PKG_EXPORT custom_pkg_msg_control_signal_common : public MATLABROSMsgInterface<custom_pkg::control_signal> {
  public:
    virtual ~custom_pkg_msg_control_signal_common(){}
    virtual void copy_from_struct(custom_pkg::control_signal* msg, const matlab::data::Struct& arr, MultiLibLoader loader); 
    //----------------------------------------------------------------------------
    virtual MDArray_T get_arr(MDFactory_T& factory, const custom_pkg::control_signal* msg, MultiLibLoader loader, size_t size = 1);
};
  void custom_pkg_msg_control_signal_common::copy_from_struct(custom_pkg::control_signal* msg, const matlab::data::Struct& arr,
               MultiLibLoader loader) {
    try {
        //header
        const matlab::data::StructArray header_arr = arr["Header"];
        auto msgClassPtr_header = getCommonObject<std_msgs::Header>("std_msgs_msg_Header_common",loader);
        msgClassPtr_header->copy_from_struct(&msg->header,header_arr[0],loader);
    } catch (matlab::data::InvalidFieldNameException&) {
        throw std::invalid_argument("Field 'Header' is missing.");
    } catch (matlab::Exception&) {
        throw std::invalid_argument("Field 'Header' is wrong type; expected a struct.");
    }
    try {
        //accel
        const matlab::data::TypedArray<float> accel_arr = arr["Accel"];
        msg->accel = accel_arr[0];
    } catch (matlab::data::InvalidFieldNameException&) {
        throw std::invalid_argument("Field 'Accel' is missing.");
    } catch (matlab::Exception&) {
        throw std::invalid_argument("Field 'Accel' is wrong type; expected a single.");
    }
    try {
        //steer
        const matlab::data::TypedArray<float> steer_arr = arr["Steer"];
        msg->steer = steer_arr[0];
    } catch (matlab::data::InvalidFieldNameException&) {
        throw std::invalid_argument("Field 'Steer' is missing.");
    } catch (matlab::Exception&) {
        throw std::invalid_argument("Field 'Steer' is wrong type; expected a single.");
    }
    try {
        //status
        const matlab::data::TypedArray<int8_t> status_arr = arr["Status"];
        msg->status = status_arr[0];
    } catch (matlab::data::InvalidFieldNameException&) {
        throw std::invalid_argument("Field 'Status' is missing.");
    } catch (matlab::Exception&) {
        throw std::invalid_argument("Field 'Status' is wrong type; expected a int8.");
    }
  }
  //----------------------------------------------------------------------------
  MDArray_T custom_pkg_msg_control_signal_common::get_arr(MDFactory_T& factory, const custom_pkg::control_signal* msg,
       MultiLibLoader loader, size_t size) {
    auto outArray = factory.createStructArray({size,1},{"MessageType","Header","Accel","Steer","Status"});
    for(size_t ctr = 0; ctr < size; ctr++){
    outArray[ctr]["MessageType"] = factory.createCharArray("custom_pkg/control_signal");
    // header
    auto currentElement_header = (msg + ctr)->header;
    auto msgClassPtr_header = getCommonObject<std_msgs::Header>("std_msgs_msg_Header_common",loader);
    outArray[ctr]["Header"] = msgClassPtr_header->get_arr(factory, &currentElement_header, loader);
    // accel
    auto currentElement_accel = (msg + ctr)->accel;
    outArray[ctr]["Accel"] = factory.createScalar(currentElement_accel);
    // steer
    auto currentElement_steer = (msg + ctr)->steer;
    outArray[ctr]["Steer"] = factory.createScalar(currentElement_steer);
    // status
    auto currentElement_status = (msg + ctr)->status;
    outArray[ctr]["Status"] = factory.createScalar(currentElement_status);
    }
    return std::move(outArray);
  } 
class CUSTOM_PKG_EXPORT custom_pkg_control_signal_message : public ROSMsgElementInterfaceFactory {
  public:
    virtual ~custom_pkg_control_signal_message(){}
    virtual std::shared_ptr<MATLABPublisherInterface> generatePublisherInterface(ElementType type);
    virtual std::shared_ptr<MATLABSubscriberInterface> generateSubscriberInterface(ElementType type);
    virtual std::shared_ptr<MATLABRosbagWriterInterface> generateRosbagWriterInterface(ElementType type);
};  
  std::shared_ptr<MATLABPublisherInterface> 
          custom_pkg_control_signal_message::generatePublisherInterface(ElementType type){
    if(type != eMessage){
        throw std::invalid_argument("Wrong input, Expected eMessage");
    }
    return std::make_shared<ROSPublisherImpl<custom_pkg::control_signal,custom_pkg_msg_control_signal_common>>();
  }
  std::shared_ptr<MATLABSubscriberInterface> 
         custom_pkg_control_signal_message::generateSubscriberInterface(ElementType type){
    if(type != eMessage){
        throw std::invalid_argument("Wrong input, Expected eMessage");
    }
    return std::make_shared<ROSSubscriberImpl<custom_pkg::control_signal,custom_pkg::control_signal::ConstPtr,custom_pkg_msg_control_signal_common>>();
  }
#include "ROSbagTemplates.hpp" 
  std::shared_ptr<MATLABRosbagWriterInterface>
         custom_pkg_control_signal_message::generateRosbagWriterInterface(ElementType type){
    if(type != eMessage){
        throw std::invalid_argument("Wrong input, Expected eMessage");
    }
    return std::make_shared<ROSBagWriterImpl<custom_pkg::control_signal,custom_pkg_msg_control_signal_common>>();
  }
#include "register_macro.hpp"
// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
CLASS_LOADER_REGISTER_CLASS(custom_pkg_msg_control_signal_common, MATLABROSMsgInterface<custom_pkg::control_signal>)
CLASS_LOADER_REGISTER_CLASS(custom_pkg_control_signal_message, ROSMsgElementInterfaceFactory)
#ifdef _MSC_VER
#pragma warning(pop)
#else
#pragma GCC diagnostic pop
#endif //_MSC_VER
//gen-1