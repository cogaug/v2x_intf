# SAE ASN.1 modules

Put the official SAE ASN.1 module files (`*.asn`) in this directory. They are
licensed by SAE International and are not in this repository: git ignores
every `.asn` file here, so only this README is committed.

## Setup

1. Obtain the official
   [SAE J2735ASN_202409 package](https://www.sae.org/standards/j2735asn_202409-v2x-communications-message-set-dictionary-asn-file).
2. Extract the downloaded archive.
3. Copy all of its `.asn` files directly into this directory (no
   subdirectories).

The result should look like this:

```text
v2x_core/asn1/
|-- README.md
|-- J2735-Common-2024-rel-v1.1.2.asn
|-- J2735-MessageFrame-2024-rel-v1.1.1.asn
|-- J3224-SensorDataSharingMessage-2024-rel-v1.1.asn
|-- ... (all other *.asn files)
```

Copy the files before `colcon build` (or `pip install .`): the build installs
the `.asn` files found here together with `v2x_core/asn1_itt/ITT-V2V.asn`.
Without them the codecs fail at startup because the ASN.1 modules are missing.

Check that SAE's license terms permit your use before you copy the files
anywhere else. Do not commit them.
