import acl
import numpy as np

# Ascend ACL 内存分配、数据拷贝方向及 FP16 类型对应的常量。
ACL_MEM_MALLOC_HUGE_FIRST = 0
ACL_MEMCPY_HOST_TO_DEVICE = 1
ACL_MEMCPY_DEVICE_TO_HOST = 2
ACL_FLOAT16 = 1


class AscendInfer:
    """使用 Ascend ACL 管理 OM 模型和设备内存，并执行单次前向推理。

    初始化时分配可重复使用的输入、输出缓冲区；调用 infer() 时，
    输入和输出数据在主机内存与 Ascend 设备内存之间传输。
    """

    def __init__(self, om_path, device_id=0):
        # 初始化 ACL 运行时、选择目标设备，并创建后续模型操作使用的上下文。
        acl.init()
        acl.rt.set_device(device_id)
        self.device_id = device_id
        self.context, _ = acl.rt.create_context(device_id)

        # 加载离线 OM 模型并读取描述信息，以确定输入输出缓冲区大小和数据类型。
        self.model_id, ret = acl.mdl.load_from_file(om_path)
        if ret != 0:
            raise RuntimeError(f"load model failed, ret={ret}")

        self.desc = acl.mdl.create_desc()
        acl.mdl.get_desc(self.desc, self.model_id)
        self.input_dtype = acl.mdl.get_input_data_type(self.desc, 0)

        self.input_num = acl.mdl.get_num_inputs(self.desc)
        self.output_num = acl.mdl.get_num_outputs(self.desc)

        self.input_size = acl.mdl.get_input_size_by_index(self.desc, 0)
        self.output_sizes = [
            acl.mdl.get_output_size_by_index(self.desc, i)
            for i in range(self.output_num)
        ]
        self.output_dtypes = [
            acl.mdl.get_output_data_type(self.desc, i)
            for i in range(self.output_num)
        ]

        # 输入输出数据集绑定设备侧缓冲区；后续推理复用这些内存，
        # 避免在每帧处理时重复创建数据集和申请设备内存。
        self.input_dataset = acl.mdl.create_dataset()
        self.input_buffer, _ = acl.rt.malloc(self.input_size, ACL_MEM_MALLOC_HUGE_FIRST)
        self.input_data_buffer = acl.create_data_buffer(self.input_buffer, self.input_size)
        acl.mdl.add_dataset_buffer(self.input_dataset, self.input_data_buffer)

        self.output_dataset = acl.mdl.create_dataset()
        self.output_buffers = []
        for size in self.output_sizes:
            out_buf, _ = acl.rt.malloc(size, ACL_MEM_MALLOC_HUGE_FIRST)
            out_data_buffer = acl.create_data_buffer(out_buf, size)
            acl.mdl.add_dataset_buffer(self.output_dataset, out_data_buffer)
            self.output_buffers.append(out_buf)

    def infer(self, input_np):
        """执行一次模型推理。

        输入为与模型输入尺寸、布局和类型相符的 NumPy 数组；
        返回值是按模型输出顺序排列的 NumPy 数组列表。
        """
        input_np = np.ascontiguousarray(input_np)

        # 将主机侧连续数组转为字节数据，再复制到预分配的设备输入缓冲区。
        input_bytes = input_np.tobytes()
        input_ptr = acl.util.bytes_to_ptr(input_bytes)
        acl.rt.memcpy(
            self.input_buffer,
            self.input_size,
            input_ptr,
            len(input_bytes),
            ACL_MEMCPY_HOST_TO_DEVICE,
        )

        # 在设备上同步执行模型；非零返回码表示 ACL 执行失败并立即报错。
        ret = acl.mdl.execute(self.model_id, self.input_dataset, self.output_dataset)
        if ret != 0:
            raise RuntimeError(f"execute failed, ret={ret}")

        # 逐个读取模型输出：复制回主机、按 FP16/FP32 解码，
        # 并依据模型描述恢复张量形状，供上层后处理使用。
        outputs = []
        for i in range(self.output_num):
            size = self.output_sizes[i]
            host_buf, _ = acl.rt.malloc_host(size)
            acl.rt.memcpy(
                host_buf,
                size,
                self.output_buffers[i],
                size,
                ACL_MEMCPY_DEVICE_TO_HOST,
            )
            bytes_out = acl.util.ptr_to_bytes(host_buf, size)
            if self.output_dtypes[i] == ACL_FLOAT16:
                arr = np.frombuffer(bytes_out, dtype=np.float16).astype(np.float32)
            else:
                arr = np.frombuffer(bytes_out, dtype=np.float32)
            dims, _ = acl.mdl.get_output_dims(self.desc, i)
            arr = arr.reshape(dims['dims'])
            outputs.append(arr)
            acl.rt.free_host(host_buf)

        return outputs

    def release(self):
        """释放推理期间申请的资源。

        在节点正常关闭时调用，避免模型、数据集、缓冲区和设备上下文残留。
        """
        acl.mdl.destroy_dataset(self.input_dataset)
        acl.mdl.destroy_dataset(self.output_dataset)
        acl.rt.free(self.input_buffer)
        for buf in self.output_buffers:
            acl.rt.free(buf)
        acl.mdl.destroy_desc(self.desc)
        acl.mdl.unload(self.model_id)
        acl.rt.destroy_context(self.context)
        acl.rt.reset_device(self.device_id)
        acl.finalize()