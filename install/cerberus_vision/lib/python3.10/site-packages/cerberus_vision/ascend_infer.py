import acl
import numpy as np

ACL_MEM_MALLOC_HUGE_FIRST = 0
ACL_MEMCPY_HOST_TO_DEVICE = 1
ACL_MEMCPY_DEVICE_TO_HOST = 2
ACL_FLOAT16 = 1


class AscendInfer:
    def __init__(self, om_path, device_id=0):
        acl.init()
        acl.rt.set_device(device_id)
        self.device_id = device_id
        self.context, _ = acl.rt.create_context(device_id)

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

        # 预先创建输入/输出 dataset 和 buffer（每次推理复用）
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
        input_np = np.ascontiguousarray(input_np)

        # Host → Device 拷贝输入数据
        input_bytes = input_np.tobytes()
        input_ptr = acl.util.bytes_to_ptr(input_bytes)
        acl.rt.memcpy(
            self.input_buffer,
            self.input_size,
            input_ptr,
            len(input_bytes),
            ACL_MEMCPY_HOST_TO_DEVICE,
        )

        # 执行同步推理
        ret = acl.mdl.execute(self.model_id, self.input_dataset, self.output_dataset)
        if ret != 0:
            raise RuntimeError(f"execute failed, ret={ret}")

        # Device → Host 拷贝输出数据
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