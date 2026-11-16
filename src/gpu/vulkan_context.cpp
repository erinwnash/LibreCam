#include "vulkan_context.hpp"

#ifdef _WIN32
#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#else
#include <dlfcn.h>
#endif

#define VK_NO_PROTOTYPES
#include <vulkan/vulkan.h>

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <map>
#include <vector>

#include "spirv_data.hpp"

namespace librecam::gpu {

namespace {

#define LIBRECAM_VK_FUNCTIONS(X)              \
  X(vkCreateInstance)                         \
  X(vkDestroyInstance)                        \
  X(vkEnumeratePhysicalDevices)               \
  X(vkGetPhysicalDeviceProperties)            \
  X(vkGetPhysicalDeviceQueueFamilyProperties) \
  X(vkGetPhysicalDeviceMemoryProperties)      \
  X(vkCreateDevice)                           \
  X(vkDestroyDevice)                          \
  X(vkGetDeviceQueue)                         \
  X(vkCreateBuffer)                           \
  X(vkDestroyBuffer)                          \
  X(vkGetBufferMemoryRequirements)            \
  X(vkAllocateMemory)                         \
  X(vkFreeMemory)                             \
  X(vkBindBufferMemory)                       \
  X(vkMapMemory)                              \
  X(vkUnmapMemory)                            \
  X(vkCreateShaderModule)                     \
  X(vkDestroyShaderModule)                    \
  X(vkCreateDescriptorSetLayout)              \
  X(vkDestroyDescriptorSetLayout)             \
  X(vkCreatePipelineLayout)                   \
  X(vkDestroyPipelineLayout)                  \
  X(vkCreateComputePipelines)                 \
  X(vkDestroyPipeline)                        \
  X(vkCreateDescriptorPool)                   \
  X(vkDestroyDescriptorPool)                  \
  X(vkAllocateDescriptorSets)                 \
  X(vkUpdateDescriptorSets)                   \
  X(vkCreateCommandPool)                      \
  X(vkDestroyCommandPool)                     \
  X(vkAllocateCommandBuffers)                 \
  X(vkResetCommandBuffer)                     \
  X(vkBeginCommandBuffer)                     \
  X(vkEndCommandBuffer)                       \
  X(vkCmdBindPipeline)                        \
  X(vkCmdBindDescriptorSets)                  \
  X(vkCmdPushConstants)                       \
  X(vkCmdDispatch)                            \
  X(vkCmdCopyBuffer)                          \
  X(vkCmdPipelineBarrier)                     \
  X(vkQueueSubmit)                            \
  X(vkQueueWaitIdle)

struct Functions {
#define X(name) PFN_##name name = nullptr;
  LIBRECAM_VK_FUNCTIONS(X)
#undef X
};

struct LoaderHandle {
#ifdef _WIN32
  HMODULE lib = nullptr;
#else
  void* lib = nullptr;
#endif
};

constexpr std::uint32_t kMaxBindings = 8;

struct Pipeline {
  VkShaderModule shader = VK_NULL_HANDLE;
  VkDescriptorSetLayout set_layout = VK_NULL_HANDLE;
  VkPipelineLayout layout = VK_NULL_HANDLE;
  VkPipeline pipeline = VK_NULL_HANDLE;
};

}  // namespace

struct VulkanContext::Impl {
  LoaderHandle loader;
  Functions fn;
  VkInstance instance = VK_NULL_HANDLE;
  VkPhysicalDevice physical = VK_NULL_HANDLE;
  VkDevice device = VK_NULL_HANDLE;
  VkQueue queue = VK_NULL_HANDLE;
  std::uint32_t family = 0;
  VkPhysicalDeviceMemoryProperties memory{};
  VkCommandPool command_pool = VK_NULL_HANDLE;
  VkCommandBuffer command = VK_NULL_HANDLE;
  std::string name;
  std::map<std::string, Pipeline> pipelines;

  struct Buffer {
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
  };

  bool open_loader(PFN_vkGetInstanceProcAddr& get_proc) {
#ifdef _WIN32
    loader.lib = LoadLibraryA("vulkan-1.dll");
    if (loader.lib == nullptr) {
      return false;
    }
    get_proc = reinterpret_cast<PFN_vkGetInstanceProcAddr>(
        reinterpret_cast<void*>(GetProcAddress(loader.lib, "vkGetInstanceProcAddr")));
#elif defined(__APPLE__)
    // Apple GPUs run Vulkan through MoltenVK (Apache-2.0): the Vulkan loader if installed, else
    // MoltenVK itself, from the system, Homebrew or next to the executable.
    for (const char* name : {"libvulkan.1.dylib", "libvulkan.dylib", "libMoltenVK.dylib",
                             "/opt/homebrew/lib/libvulkan.1.dylib", "/opt/homebrew/lib/libMoltenVK.dylib",
                             "/usr/local/lib/libvulkan.1.dylib", "/usr/local/lib/libMoltenVK.dylib"}) {
      loader.lib = dlopen(name, RTLD_NOW | RTLD_LOCAL);
      if (loader.lib != nullptr) {
        break;
      }
    }
    if (loader.lib == nullptr) {
      return false;
    }
    get_proc =
        reinterpret_cast<PFN_vkGetInstanceProcAddr>(dlsym(loader.lib, "vkGetInstanceProcAddr"));
#else
    loader.lib = dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);
    if (loader.lib == nullptr) {
      loader.lib = dlopen("libvulkan.so", RTLD_NOW | RTLD_LOCAL);
    }
    if (loader.lib == nullptr) {
      return false;
    }
    get_proc =
        reinterpret_cast<PFN_vkGetInstanceProcAddr>(dlsym(loader.lib, "vkGetInstanceProcAddr"));
#endif
    return get_proc != nullptr;
  }

  bool init() {
    PFN_vkGetInstanceProcAddr get_proc = nullptr;
    if (!open_loader(get_proc)) {
      return false;
    }
    const auto create_instance =
        reinterpret_cast<PFN_vkCreateInstance>(get_proc(nullptr, "vkCreateInstance"));
    if (create_instance == nullptr) {
      return false;
    }
    VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
    app.pApplicationName = "librecam";
    app.apiVersion = VK_API_VERSION_1_1;
    VkInstanceCreateInfo instance_info{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    instance_info.pApplicationInfo = &app;
#ifdef __APPLE__
    // MoltenVK is a "portability" implementation: the loader hides it unless asked.
    const char* instance_extensions[] = {"VK_KHR_portability_enumeration"};
    instance_info.flags = VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR;
    instance_info.enabledExtensionCount = 1;
    instance_info.ppEnabledExtensionNames = instance_extensions;
    if (create_instance(&instance_info, nullptr, &instance) != VK_SUCCESS) {
      instance_info.flags = 0;  // a MoltenVK or loader without the extension
      instance_info.enabledExtensionCount = 0;
      instance_info.ppEnabledExtensionNames = nullptr;
      if (create_instance(&instance_info, nullptr, &instance) != VK_SUCCESS) {
        return false;
      }
    }
#else
    if (create_instance(&instance_info, nullptr, &instance) != VK_SUCCESS) {
      return false;
    }
#endif
#define X(fname) fn.fname = reinterpret_cast<PFN_##fname>(get_proc(instance, #fname));
    LIBRECAM_VK_FUNCTIONS(X)
#undef X
    bool complete = true;
#define X(fname) complete = complete && fn.fname != nullptr;
    LIBRECAM_VK_FUNCTIONS(X)
#undef X
    if (!complete) {
      return false;
    }

    std::uint32_t count = 0;
    fn.vkEnumeratePhysicalDevices(instance, &count, nullptr);
    std::vector<VkPhysicalDevice> devices(count);
    if (count == 0 || fn.vkEnumeratePhysicalDevices(instance, &count, devices.data()) < 0) {
      return false;
    }
    // Prefer a discrete GPU, then an integrated one; software rasterisers are left alone unless
    // LIBRECAM_GPU=any (used to run the kernels on machines without a GPU).
    const char* mode = std::getenv("LIBRECAM_GPU");
    const bool allow_software = mode != nullptr && std::string(mode) == "any";
    int best_rank = 0;
    for (VkPhysicalDevice candidate : devices) {
      VkPhysicalDeviceProperties props;
      fn.vkGetPhysicalDeviceProperties(candidate, &props);
      int rank = 0;
      if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU) {
        rank = 3;
      } else if (props.deviceType == VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU) {
        rank = 2;
      } else if (props.deviceType != VK_PHYSICAL_DEVICE_TYPE_CPU || allow_software) {
        rank = 1;
      }
      if (rank > best_rank) {
        best_rank = rank;
        physical = candidate;
        name = props.deviceName;
      }
    }
    if (physical == VK_NULL_HANDLE) {
      return false;
    }

    std::uint32_t families = 0;
    fn.vkGetPhysicalDeviceQueueFamilyProperties(physical, &families, nullptr);
    std::vector<VkQueueFamilyProperties> properties(families);
    fn.vkGetPhysicalDeviceQueueFamilyProperties(physical, &families, properties.data());
    bool found = false;
    for (std::uint32_t i = 0; i < families; ++i) {
      if ((properties[i].queueFlags & VK_QUEUE_COMPUTE_BIT) != 0) {
        family = i;
        found = true;
        break;
      }
    }
    if (!found) {
      return false;
    }
    const float priority = 1.0F;
    VkDeviceQueueCreateInfo queue_info{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
    queue_info.queueFamilyIndex = family;
    queue_info.queueCount = 1;
    queue_info.pQueuePriorities = &priority;
    VkDeviceCreateInfo device_info{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
    device_info.queueCreateInfoCount = 1;
    device_info.pQueueCreateInfos = &queue_info;
#ifdef __APPLE__
    // A portability device must say it knows it is a subset of Vulkan.
    const char* device_extensions[] = {"VK_KHR_portability_subset"};
    device_info.enabledExtensionCount = 1;
    device_info.ppEnabledExtensionNames = device_extensions;
#endif
    if (fn.vkCreateDevice(physical, &device_info, nullptr, &device) != VK_SUCCESS) {
      return false;
    }
    fn.vkGetDeviceQueue(device, family, 0, &queue);
    fn.vkGetPhysicalDeviceMemoryProperties(physical, &memory);

    VkCommandPoolCreateInfo pool_info{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    pool_info.queueFamilyIndex = family;
    pool_info.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    if (fn.vkCreateCommandPool(device, &pool_info, nullptr, &command_pool) != VK_SUCCESS) {
      return false;
    }
    VkCommandBufferAllocateInfo alloc{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
    alloc.commandPool = command_pool;
    alloc.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    alloc.commandBufferCount = 1;
    return fn.vkAllocateCommandBuffers(device, &alloc, &command) == VK_SUCCESS;
  }

  void shutdown() {
    if (device != VK_NULL_HANDLE) {
      if (queue != VK_NULL_HANDLE) {
        fn.vkQueueWaitIdle(queue);
      }
      for (auto& [key, p] : pipelines) {
        fn.vkDestroyPipeline(device, p.pipeline, nullptr);
        fn.vkDestroyPipelineLayout(device, p.layout, nullptr);
        fn.vkDestroyDescriptorSetLayout(device, p.set_layout, nullptr);
        fn.vkDestroyShaderModule(device, p.shader, nullptr);
      }
      pipelines.clear();
      if (command_pool != VK_NULL_HANDLE) {
        fn.vkDestroyCommandPool(device, command_pool, nullptr);
      }
      fn.vkDestroyDevice(device, nullptr);
    }
    if (instance != VK_NULL_HANDLE && fn.vkDestroyInstance != nullptr) {
      fn.vkDestroyInstance(instance, nullptr);
    }
#ifdef _WIN32
    if (loader.lib != nullptr) {
      FreeLibrary(loader.lib);
    }
#else
    if (loader.lib != nullptr) {
      dlclose(loader.lib);
    }
#endif
  }

  bool find_memory(std::uint32_t type_bits, VkMemoryPropertyFlags want,
                   std::uint32_t& index) const {
    for (std::uint32_t i = 0; i < memory.memoryTypeCount; ++i) {
      if (((type_bits >> i) & 1U) != 0 && (memory.memoryTypes[i].propertyFlags & want) == want) {
        index = i;
        return true;
      }
    }
    return false;
  }

  bool make_buffer(VkDeviceSize size, VkBufferUsageFlags usage, VkMemoryPropertyFlags props,
                   Buffer& out) {
    VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    info.size = std::max<VkDeviceSize>(size, 4);
    info.usage = usage;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (fn.vkCreateBuffer(device, &info, nullptr, &out.buffer) != VK_SUCCESS) {
      return false;
    }
    VkMemoryRequirements req;
    fn.vkGetBufferMemoryRequirements(device, out.buffer, &req);
    VkMemoryAllocateInfo alloc{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    alloc.allocationSize = req.size;
    if (!find_memory(req.memoryTypeBits, props, alloc.memoryTypeIndex) ||
        fn.vkAllocateMemory(device, &alloc, nullptr, &out.memory) != VK_SUCCESS) {
      return false;
    }
    return fn.vkBindBufferMemory(device, out.buffer, out.memory, 0) == VK_SUCCESS;
  }

  void destroy_buffer(Buffer& b) {
    if (b.buffer != VK_NULL_HANDLE) {
      fn.vkDestroyBuffer(device, b.buffer, nullptr);
    }
    if (b.memory != VK_NULL_HANDLE) {
      fn.vkFreeMemory(device, b.memory, nullptr);
    }
    b = Buffer{};
  }

  const Pipeline* pipeline_for(const std::string& kernel, std::uint32_t bindings,
                               std::size_t push_bytes) {
    const auto found = pipelines.find(kernel);
    if (found != pipelines.end()) {
      return &found->second;
    }
    const SpirvModule module = find_spirv(kernel);
    if (module.bytes == nullptr || module.size % 4 != 0 || bindings > kMaxBindings) {
      return nullptr;
    }
    std::vector<std::uint32_t> code(module.size / 4);
    std::memcpy(code.data(), module.bytes, module.size);
    Pipeline p;
    VkShaderModuleCreateInfo module_info{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    module_info.codeSize = module.size;
    module_info.pCode = code.data();
    std::vector<VkDescriptorSetLayoutBinding> binds(bindings);
    for (std::uint32_t i = 0; i < bindings; ++i) {
      binds[i] = VkDescriptorSetLayoutBinding{i, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1,
                                              VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
    }
    VkDescriptorSetLayoutCreateInfo set_info{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    set_info.bindingCount = bindings;
    set_info.pBindings = binds.data();
    const VkPushConstantRange range{VK_SHADER_STAGE_COMPUTE_BIT, 0,
                                    static_cast<std::uint32_t>(push_bytes)};
    VkPipelineLayoutCreateInfo layout_info{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layout_info.setLayoutCount = 1;
    layout_info.pushConstantRangeCount = push_bytes > 0 ? 1 : 0;
    layout_info.pPushConstantRanges = &range;
    bool ok =
        fn.vkCreateShaderModule(device, &module_info, nullptr, &p.shader) == VK_SUCCESS &&
        fn.vkCreateDescriptorSetLayout(device, &set_info, nullptr, &p.set_layout) == VK_SUCCESS;
    if (ok) {
      layout_info.pSetLayouts = &p.set_layout;
      ok = fn.vkCreatePipelineLayout(device, &layout_info, nullptr, &p.layout) == VK_SUCCESS;
    }
    if (ok) {
      const VkPipelineShaderStageCreateInfo stage{
          VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO,
          nullptr,
          0,
          VK_SHADER_STAGE_COMPUTE_BIT,
          p.shader,
          "main",
          nullptr};
      const VkComputePipelineCreateInfo pipe{VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
                                             nullptr,
                                             0,
                                             stage,
                                             p.layout,
                                             VK_NULL_HANDLE,
                                             0};
      ok = fn.vkCreateComputePipelines(device, VK_NULL_HANDLE, 1, &pipe, nullptr, &p.pipeline) ==
           VK_SUCCESS;
    }
    if (!ok) {
      fn.vkDestroyPipeline(device, p.pipeline, nullptr);
      fn.vkDestroyPipelineLayout(device, p.layout, nullptr);
      fn.vkDestroyDescriptorSetLayout(device, p.set_layout, nullptr);
      fn.vkDestroyShaderModule(device, p.shader, nullptr);
      return nullptr;
    }
    return &pipelines.emplace(kernel, p).first->second;
  }

  template <typename Record>
  bool submit_once(Record&& record) {
    if (fn.vkResetCommandBuffer(command, 0) != VK_SUCCESS) {
      return false;
    }
    VkCommandBufferBeginInfo begin{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    if (fn.vkBeginCommandBuffer(command, &begin) != VK_SUCCESS) {
      return false;
    }
    record();
    if (fn.vkEndCommandBuffer(command) != VK_SUCCESS) {
      return false;
    }
    VkSubmitInfo submit_info{VK_STRUCTURE_TYPE_SUBMIT_INFO};
    submit_info.commandBufferCount = 1;
    submit_info.pCommandBuffers = &command;
    return fn.vkQueueSubmit(queue, 1, &submit_info, VK_NULL_HANDLE) == VK_SUCCESS &&
           fn.vkQueueWaitIdle(queue) == VK_SUCCESS;
  }

  bool run(const std::string& kernel, std::span<const KernelInput> inputs,
           std::span<const KernelOutput> outputs, const void* push, std::size_t push_bytes,
           std::uint32_t groups_x, std::uint32_t groups_y) {
    const auto bindings = static_cast<std::uint32_t>(inputs.size() + outputs.size());
    const Pipeline* p = pipeline_for(kernel, bindings, push_bytes);
    if (p == nullptr) {
      return false;
    }
    constexpr VkMemoryPropertyFlags kHost =
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    std::size_t staging_bytes = 4;
    for (const KernelInput& in : inputs) {
      staging_bytes = std::max(staging_bytes, in.bytes);
    }
    for (const KernelOutput& out : outputs) {
      staging_bytes = std::max(staging_bytes, out.bytes);
    }

    std::vector<Buffer> buffers(bindings);
    Buffer staging;
    VkDescriptorPool pool = VK_NULL_HANDLE;
    const auto release = [&] {
      if (pool != VK_NULL_HANDLE) {
        fn.vkDestroyDescriptorPool(device, pool, nullptr);
      }
      for (Buffer& b : buffers) {
        destroy_buffer(b);
      }
      destroy_buffer(staging);
    };

    bool ok = make_buffer(staging_bytes,
                          VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                          kHost, staging);
    for (std::uint32_t i = 0; ok && i < bindings; ++i) {
      const bool is_input = i < inputs.size();
      const std::size_t bytes = is_input ? inputs[i].bytes : outputs[i - inputs.size()].bytes;
      ok = make_buffer(
          bytes,
          VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
              (is_input ? VK_BUFFER_USAGE_TRANSFER_DST_BIT : VK_BUFFER_USAGE_TRANSFER_SRC_BIT),
          VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, buffers[i]);
    }
    for (std::size_t i = 0; ok && i < inputs.size(); ++i) {
      void* mapped = nullptr;
      ok = fn.vkMapMemory(device, staging.memory, 0, VK_WHOLE_SIZE, 0, &mapped) == VK_SUCCESS;
      if (!ok) {
        break;
      }
      std::memcpy(mapped, inputs[i].data, inputs[i].bytes);
      fn.vkUnmapMemory(device, staging.memory);
      const VkBufferCopy region{0, 0, inputs[i].bytes};
      ok = submit_once(
          [&] { fn.vkCmdCopyBuffer(command, staging.buffer, buffers[i].buffer, 1, &region); });
    }
    if (ok) {
      const VkDescriptorPoolSize size{VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, std::max(bindings, 1U)};
      VkDescriptorPoolCreateInfo pool_info{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
      pool_info.maxSets = 1;
      pool_info.poolSizeCount = 1;
      pool_info.pPoolSizes = &size;
      ok = fn.vkCreateDescriptorPool(device, &pool_info, nullptr, &pool) == VK_SUCCESS;
    }
    VkDescriptorSet set = VK_NULL_HANDLE;
    if (ok) {
      VkDescriptorSetAllocateInfo set_info{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
      set_info.descriptorPool = pool;
      set_info.descriptorSetCount = 1;
      set_info.pSetLayouts = &p->set_layout;
      ok = fn.vkAllocateDescriptorSets(device, &set_info, &set) == VK_SUCCESS;
    }
    if (ok) {
      std::vector<VkDescriptorBufferInfo> infos(bindings);
      std::vector<VkWriteDescriptorSet> writes(bindings);
      for (std::uint32_t i = 0; i < bindings; ++i) {
        infos[i] = VkDescriptorBufferInfo{buffers[i].buffer, 0, VK_WHOLE_SIZE};
        writes[i] = VkWriteDescriptorSet{
            VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, nullptr, set,       i,      0, 1,
            VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,      nullptr, &infos[i], nullptr};
      }
      fn.vkUpdateDescriptorSets(device, bindings, writes.data(), 0, nullptr);
      ok = submit_once([&] {
        fn.vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_COMPUTE, p->pipeline);
        fn.vkCmdBindDescriptorSets(command, VK_PIPELINE_BIND_POINT_COMPUTE, p->layout, 0, 1, &set,
                                   0, nullptr);
        if (push_bytes > 0) {
          fn.vkCmdPushConstants(command, p->layout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                                static_cast<std::uint32_t>(push_bytes), push);
        }
        fn.vkCmdDispatch(command, groups_x, groups_y, 1);
      });
    }
    for (std::size_t i = 0; ok && i < outputs.size(); ++i) {
      const VkBufferCopy region{0, 0, outputs[i].bytes};
      ok = submit_once([&] {
        fn.vkCmdCopyBuffer(command, buffers[inputs.size() + i].buffer, staging.buffer, 1, &region);
      });
      void* mapped = nullptr;
      ok = ok && fn.vkMapMemory(device, staging.memory, 0, VK_WHOLE_SIZE, 0, &mapped) == VK_SUCCESS;
      if (ok) {
        std::memcpy(outputs[i].data, mapped, outputs[i].bytes);
        fn.vkUnmapMemory(device, staging.memory);
      }
    }
    release();
    return ok;
  }
};

VulkanContext::VulkanContext() : impl_(std::make_unique<Impl>()) {}

VulkanContext::~VulkanContext() {
  impl_->shutdown();
}

std::unique_ptr<VulkanContext> VulkanContext::create() {
  std::unique_ptr<VulkanContext> context(new VulkanContext());
  if (!context->impl_->init()) {
    return nullptr;
  }
  return context;
}

const std::string& VulkanContext::device_name() const {
  return impl_->name;
}

bool VulkanContext::run(const std::string& name, std::span<const KernelInput> inputs,
                        std::span<const KernelOutput> outputs, const void* push,
                        std::size_t push_bytes, std::uint32_t groups_x, std::uint32_t groups_y) {
  return impl_->run(name, inputs, outputs, push, push_bytes, groups_x, groups_y);
}

}  // namespace librecam::gpu
