#![forbid(unsafe_code)]

mod previews;

use std::env;
use std::fmt::Write as _;
use std::fs;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode};

use anyhow::{Context, Result, bail, ensure};

const HEADER_LEN: usize = 16;
const FLASH_BASE: u32 = 0x0800_5800;
const FLASH_MAX_BYTES: usize = 100 * 1024;
const FLASH_END: u32 = FLASH_BASE + FLASH_MAX_BYTES as u32;
const EXPECTED_INITIAL_SP: u32 = 0x2000_6000;
const VECTOR_TABLE_WORDS: usize = 82; // 16 Cortex-M core exceptions + 66 N32L403 IRQs
const REQUIRED_NONZERO_VECTORS: &[(usize, &str)] = &[
    (1, "Reset"),
    (2, "NMI"),
    (3, "HardFault"),
    (15, "SysTick"),
    (22, "EXTI0"),
    (23, "EXTI1"),
    (24, "EXTI2"),
    (35, "ADC"),
    (46, "TIM4"),
];

const CPU_BLOCK: &str = r"  <cpu>
    <name>CM4</name>
    <revision>r0p1</revision>
    <endian>little</endian>
    <mpuPresent>true</mpuPresent>
    <fpuPresent>true</fpuPresent>
    <nvicPrioBits>4</nvicPrioBits>
    <vendorSystickConfig>false</vendorSystickConfig>
  </cpu>
";

const MISSING_TAIL_IRQS: &str = r"      <interrupt>
        <name>LCD</name>
        <description>LCD global interrupt</description>
        <value>59</value>
      </interrupt>
      <interrupt>
        <name>SAC</name>
        <description>SAC global interrupt</description>
        <value>60</value>
      </interrupt>
      <interrupt>
        <name>MMU</name>
        <description>MMU global interrupt</description>
        <value>61</value>
      </interrupt>
      <interrupt>
        <name>RAMC_PERR</name>
        <description>RAM parity error interrupt</description>
        <value>63</value>
      </interrupt>
      <interrupt>
        <name>UCDR</name>
        <description>UCDR error interrupt</description>
        <value>65</value>
      </interrupt>
";

fn main() -> ExitCode {
    match run() {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("error: {err:#}");
            ExitCode::FAILURE
        }
    }
}

fn run() -> Result<()> {
    let mut args = env::args().skip(1);
    let Some(cmd) = args.next() else {
        bail!("usage: xtask <patch-svd | pack-firmware <elf> <out.bin> | render-previews [dir]>");
    };
    match cmd.as_str() {
        "patch-svd" => {
            let root = repo_root()?;
            let input = root.join("crates/n32l403-pac/svd/N32L403.svd");
            let output = root.join("crates/n32l403-pac/svd/N32L403.patched.svd");
            patch_svd_file(&input, &output)
        }
        "pack-firmware" => {
            let elf = PathBuf::from(args.next().context("missing <elf> path")?);
            let out = PathBuf::from(args.next().context("missing <out.bin> path")?);
            pack_firmware(&elf, &out)
        }
        "render-previews" => {
            let out_dir = match args.next() {
                Some(path) => PathBuf::from(path),
                None => repo_root()?.join("docs/previews"),
            };
            previews::render_all_previews(&out_dir)
        }
        other => bail!("unknown xtask command '{other}'"),
    }
}

fn repo_root() -> Result<PathBuf> {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    manifest_dir
        .parent()
        .and_then(Path::parent)
        .map(Path::to_path_buf)
        .context("resolving workspace root from CARGO_MANIFEST_DIR")
}

fn patch_svd_file(input: &Path, output: &Path) -> Result<()> {
    let raw = fs::read_to_string(input).with_context(|| format!("reading {}", input.display()))?;
    let patched = apply_svd_patches(&raw)?;
    fs::write(output, patched).with_context(|| format!("writing {}", output.display()))?;
    println!("patched SVD written to {}", output.display());
    Ok(())
}

fn apply_svd_patches(svd: &str) -> Result<String> {
    let mut xml = svd
        .replace("<access>write</access>", "<access>write-only</access>")
        .replace("<access>read</access>", "<access>read-only</access>");
    xml = insert_cpu_block(&xml)?;
    xml = patch_gpio_sr_offset(&xml)?;
    xml = patch_gpio_ds_fields(&xml)?;
    xml = patch_adc_dat_register(&xml)?;
    xml = patch_adc_rseq3_fields(&xml)?;
    xml = patch_gp_timer_high_offsets(&xml)?;
    xml = insert_missing_tail_irqs(&xml)?;
    Ok(xml)
}

fn replace_once(haystack: &str, needle: &str, replacement: &str, label: &str) -> Result<String> {
    let count = haystack.matches(needle).count();
    ensure!(count == 1, "expected 1 match for {label}, found {count}");
    Ok(haystack.replacen(needle, replacement, 1))
}

fn patch_register_block(
    xml: &str,
    reg_name: &str,
    transform: impl Fn(&str) -> Result<String>,
) -> Result<String> {
    let marker = format!("<name>{reg_name}</name>");
    let name_pos = xml
        .find(&marker)
        .with_context(|| format!("finding register {reg_name}"))?;
    let start = xml[..name_pos]
        .rfind("<register>")
        .with_context(|| format!("finding <register> start for {reg_name}"))?;
    let end_rel = xml[name_pos..]
        .find("</register>")
        .with_context(|| format!("finding </register> end for {reg_name}"))?;
    let end = name_pos + end_rel + "</register>".len();
    let updated = transform(&xml[start..end])?;
    let mut out = String::with_capacity(xml.len() + updated.len());
    out.push_str(&xml[..start]);
    out.push_str(&updated);
    out.push_str(&xml[end..]);
    Ok(out)
}

fn insert_cpu_block(xml: &str) -> Result<String> {
    if xml.contains("<cpu>") {
        return Ok(xml.to_owned());
    }
    let anchor = "<addressUnitBits>";
    let pos = xml
        .find(anchor)
        .context("finding <addressUnitBits> anchor for <cpu> block")?;
    let mut out = String::with_capacity(xml.len() + CPU_BLOCK.len());
    out.push_str(&xml[..pos]);
    out.push_str(CPU_BLOCK);
    out.push_str(&xml[pos..]);
    Ok(out)
}

fn patch_gpio_sr_offset(xml: &str) -> Result<String> {
    patch_register_block(xml, "GPIOx_SR", |block| {
        replace_once(
            block,
            "<addressOffset>0x30</addressOffset>",
            "<addressOffset>0x08</addressOffset>",
            "GPIOx_SR addressOffset",
        )
    })
}

fn patch_gpio_ds_fields(xml: &str) -> Result<String> {
    patch_register_block(xml, "GPIOx_DS", |block| {
        let mut out = replace_once(
            block,
            "<resetMask>0x0000ffff</resetMask>",
            "<resetMask>0xffffffff</resetMask>",
            "GPIOx_DS resetMask",
        )?;
        let fields_start = out
            .find("<fields>")
            .context("finding <fields> in GPIOx_DS")?;
        let fields_end = out
            .find("</fields>")
            .context("finding </fields> in GPIOx_DS")?
            + "</fields>".len();
        let mut rebuilt = String::from("<fields>\n");
        for pin in 0..16u32 {
            let offset = pin * 2;
            let _ = writeln!(
                rebuilt,
                "                        <field>\n\
                 \x20                           <name>DS{pin}</name>\n\
                 \x20                           <description>DS{pin}</description>\n\
                 \x20                           <bitOffset>{offset}</bitOffset>\n\
                 \x20                           <bitWidth>2</bitWidth>\n\
                 \x20                       </field>"
            );
        }
        rebuilt.push_str("                    </fields>");
        out.replace_range(fields_start..fields_end, &rebuilt);
        Ok(out)
    })
}

fn patch_adc_dat_register(xml: &str) -> Result<String> {
    patch_register_block(xml, "ADC_JDAT", |block| {
        ensure!(
            block.contains("<addressOffset>0x4c</addressOffset>"),
            "ADC_JDAT not at expected offset 0x4c"
        );
        let out = replace_once(
            block,
            "<name>ADC_JDAT</name>",
            "<name>ADC_DAT</name>",
            "ADC_JDAT name",
        )?;
        let out = replace_once(
            &out,
            "<displayName>ADC_JDAT</displayName>",
            "<displayName>ADC_DAT</displayName>",
            "ADC_JDAT displayName",
        )?;
        let out = replace_once(
            &out,
            "<description>ADC_JDAT</description>",
            "<description>ADC_DAT</description>",
            "ADC_JDAT description",
        )?;
        let out = replace_once(
            &out,
            "<name>JDAT</name>",
            "<name>DAT</name>",
            "ADC_DAT field name",
        )?;
        replace_once(
            &out,
            "<description>JDAT</description>",
            "<description>DAT</description>",
            "ADC_DAT field desc",
        )
    })
}

fn patch_adc_rseq3_fields(xml: &str) -> Result<String> {
    patch_register_block(xml, "ADC_RSEQ3", |block| {
        let mut out = block.to_owned();
        for rank in 1..=6u32 {
            let bad = rank + 6;
            out = replace_once(
                &out,
                &format!("<name>SEQ{bad}</name>"),
                &format!("<name>SEQ{rank}</name>"),
                "ADC_RSEQ3 field name",
            )?;
            out = replace_once(
                &out,
                &format!("<description>SEQ{bad}</description>"),
                &format!("<description>SEQ{rank}</description>"),
                "ADC_RSEQ3 field desc",
            )?;
        }
        Ok(out)
    })
}

fn patch_gp_timer_high_offsets(xml: &str) -> Result<String> {
    let mut out = xml.to_owned();
    for timer in ["TIM2", "TIM3", "TIM4", "TIM5", "TIM9"] {
        let marker = format!("<name>{timer}</name>");
        let name_pos = out
            .find(&marker)
            .with_context(|| format!("finding peripheral {timer}"))?;
        let p_end_rel = out[name_pos..]
            .find("</peripheral>")
            .with_context(|| format!("finding </peripheral> for {timer}"))?;
        let p_end = name_pos + p_end_rel;
        let slice = &out[name_pos..p_end];
        let mut fixed = patch_register_block(slice, "TIMx_CCMOD3", |block| {
            replace_once(
                block,
                "<addressOffset>0x50</addressOffset>",
                "<addressOffset>0x54</addressOffset>",
                "TIMx_CCMOD3 offset",
            )
        })?;
        fixed = patch_register_block(&fixed, "TIMx_CCDAT6", |block| {
            replace_once(
                block,
                "<addressOffset>0x58</addressOffset>",
                "<addressOffset>0x5c</addressOffset>",
                "TIMx_CCDAT6 offset",
            )
        })?;
        out.replace_range(name_pos..p_end, &fixed);
    }
    Ok(out)
}

fn insert_missing_tail_irqs(xml: &str) -> Result<String> {
    if xml.contains("<value>65</value>") {
        return Ok(xml.to_owned());
    }
    let anchor = "<name>TIM9</name>";
    let pos = xml
        .find(anchor)
        .context("finding TIM9 peripheral for tail IRQs")?;
    let irq_end_rel = xml[pos..]
        .find("</interrupt>")
        .context("finding TIM9 </interrupt>")?
        + "</interrupt>".len();
    let insert_at = pos + irq_end_rel;
    let mut out = String::with_capacity(xml.len() + MISSING_TAIL_IRQS.len() + 1);
    out.push_str(&xml[..insert_at]);
    out.push('\n');
    out.push_str(MISSING_TAIL_IRQS);
    out.push_str(&xml[insert_at..]);
    Ok(out)
}

fn pack_firmware(elf: &Path, out_bin: &Path) -> Result<()> {
    ensure!(elf.is_file(), "ELF binary not found: {}", elf.display());
    let raw_bin = out_bin.with_extension("raw.bin");
    if let Some(parent) = out_bin.parent() {
        fs::create_dir_all(parent)
            .with_context(|| format!("creating output directory {}", parent.display()))?;
    }

    let objcopy_status = Command::new("arm-none-eabi-objcopy")
        .args(["-O", "binary"])
        .arg(elf)
        .arg(&raw_bin)
        .status()
        .context("running arm-none-eabi-objcopy")?;
    ensure!(objcopy_status.success(), "arm-none-eabi-objcopy failed");

    let payload =
        fs::read(&raw_bin).with_context(|| format!("reading raw binary {}", raw_bin.display()))?;
    let image = build_headered_image(&payload)?;
    fs::write(out_bin, &image)
        .with_context(|| format!("writing headered image {}", out_bin.display()))?;
    fs::remove_file(&raw_bin).ok();

    println!(
        "packed {} ({} B payload, {} B with header)",
        out_bin.display(),
        payload.len(),
        image.len()
    );

    let size_status = Command::new("arm-none-eabi-size")
        .arg(elf)
        .status()
        .context("running arm-none-eabi-size")?;
    ensure!(size_status.success(), "arm-none-eabi-size failed");
    Ok(())
}

fn build_headered_image(payload: &[u8]) -> Result<Vec<u8>> {
    ensure!(
        payload.len() >= 8,
        "firmware payload too short ({} B)",
        payload.len()
    );
    let pad_len = (4 - (payload.len() % 4)) % 4;
    let padded_len = payload.len() + pad_len;
    ensure!(
        padded_len <= FLASH_MAX_BYTES,
        "firmware payload {} B (padded {} B) exceeds {} B (100 KB FLASH limit before 0x0801E800)",
        payload.len(),
        padded_len,
        FLASH_MAX_BYTES
    );

    let initial_sp = u32::from_le_bytes(
        payload
            .get(0..4)
            .context("reading initial SP")?
            .try_into()
            .context("decoding initial SP")?,
    );
    let reset_vec = u32::from_le_bytes(
        payload
            .get(4..8)
            .context("reading reset vector")?
            .try_into()
            .context("decoding reset vector")?,
    );
    ensure!(
        initial_sp == EXPECTED_INITIAL_SP,
        "unexpected initial SP 0x{initial_sp:08X} (expected 0x{EXPECTED_INITIAL_SP:08X})"
    );
    ensure!(
        (FLASH_BASE..FLASH_END).contains(&(reset_vec & !1)) && (reset_vec & 1) == 1,
        "reset vector 0x{reset_vec:08X} outside Thumb FLASH 0x{FLASH_BASE:08X}..0x{FLASH_END:08X}"
    );
    validate_vector_table(payload)?;

    let payload_len = u32::try_from(padded_len).context("payload length exceeds u32")?;
    let mut header = [0u8; HEADER_LEN];
    header[0..4].copy_from_slice(b"bin\0");
    header[4..8].copy_from_slice(&payload_len.to_le_bytes());

    let mut image = Vec::with_capacity(HEADER_LEN + padded_len);
    image.extend_from_slice(&header);
    image.extend_from_slice(payload);
    image.resize(HEADER_LEN + padded_len, 0xFF);
    Ok(image)
}

fn validate_vector_table(payload: &[u8]) -> Result<()> {
    if payload.len() < VECTOR_TABLE_WORDS * 4 {
        return Ok(());
    }
    for idx in 1..VECTOR_TABLE_WORDS {
        let off = idx * 4;
        let addr = u32::from_le_bytes(
            payload
                .get(off..off + 4)
                .context("reading vector table entry")?
                .try_into()
                .context("decoding vector table entry")?,
        );
        if addr != 0 {
            ensure!(
                (FLASH_BASE..FLASH_END).contains(&(addr & !1)) && (addr & 1) == 1,
                "vector[{idx}] 0x{addr:08X} outside Thumb FLASH 0x{FLASH_BASE:08X}..0x{FLASH_END:08X}"
            );
        }
    }
    for &(idx, name) in REQUIRED_NONZERO_VECTORS {
        let off = idx * 4;
        let addr = u32::from_le_bytes(
            payload
                .get(off..off + 4)
                .context("reading required vector")?
                .try_into()
                .context("decoding required vector")?,
        );
        ensure!(addr != 0, "required vector {name} (index {idx}) is null");
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn header_format_matches_bootloader_contract() {
        let mut payload = vec![0u8; 64];
        payload[0..4].copy_from_slice(&EXPECTED_INITIAL_SP.to_le_bytes());
        payload[4..8].copy_from_slice(&(FLASH_BASE + 0x181).to_le_bytes());
        let img = build_headered_image(&payload).unwrap();
        assert_eq!(img.len(), 16 + 64);
        assert_eq!(&img[0..4], b"bin\0");
        assert_eq!(u32::from_le_bytes(img[4..8].try_into().unwrap()), 64);
        assert_eq!(&img[8..16], &[0u8; 8]);
        assert_eq!(&img[16..], payload.as_slice());
    }

    #[test]
    fn pads_unaligned_payload_to_four_byte_word_boundary() {
        let mut payload = vec![0xAAu8; 65];
        payload[0..4].copy_from_slice(&EXPECTED_INITIAL_SP.to_le_bytes());
        payload[4..8].copy_from_slice(&(FLASH_BASE + 0x181).to_le_bytes());
        let img = build_headered_image(&payload).unwrap();
        assert_eq!(img.len(), 16 + 68);
        assert_eq!(u32::from_le_bytes(img[4..8].try_into().unwrap()), 68);
        assert_eq!(&img[16 + 65..], &[0xFF, 0xFF, 0xFF]);
    }

    #[test]
    fn rejects_payload_overlapping_settings_pages() {
        let mut payload = vec![0u8; FLASH_MAX_BYTES + 4];
        payload[0..4].copy_from_slice(&EXPECTED_INITIAL_SP.to_le_bytes());
        payload[4..8].copy_from_slice(&(FLASH_BASE + 1).to_le_bytes());
        assert!(build_headered_image(&payload).is_err());
    }

    #[test]
    fn rejects_bad_reset_vector_outside_flash() {
        let mut payload = vec![0u8; 16];
        payload[0..4].copy_from_slice(&EXPECTED_INITIAL_SP.to_le_bytes());
        payload[4..8].copy_from_slice(&0x0800_0101u32.to_le_bytes());
        assert!(build_headered_image(&payload).is_err());
    }

    #[test]
    fn validates_full_vector_table_entries_and_required_handlers() {
        let mut payload = vec![0u8; VECTOR_TABLE_WORDS * 4];
        payload[0..4].copy_from_slice(&EXPECTED_INITIAL_SP.to_le_bytes());
        let valid_fn = (FLASH_BASE + 0x201).to_le_bytes();
        for &(idx, _) in REQUIRED_NONZERO_VECTORS {
            payload[idx * 4..idx * 4 + 4].copy_from_slice(&valid_fn);
        }
        assert!(build_headered_image(&payload).is_ok());

        // Nulling TIM4 vector (index 46) must fail.
        let mut missing_tim4 = payload.clone();
        missing_tim4[46 * 4..46 * 4 + 4].fill(0);
        assert!(build_headered_image(&missing_tim4).is_err());

        // Non-Thumb (even) handler in IRQ slot must fail.
        let mut even_irq = payload;
        even_irq[20 * 4..20 * 4 + 4].copy_from_slice(&(FLASH_BASE + 0x200).to_le_bytes());
        assert!(build_headered_image(&even_irq).is_err());
    }

    #[test]
    fn svd_patch_fixes_all_known_vendor_bugs() {
        let root = repo_root().unwrap();
        let raw = fs::read_to_string(root.join("crates/n32l403-pac/svd/N32L403.svd")).unwrap();
        let patched = apply_svd_patches(&raw).unwrap();
        assert!(patched.contains("<nvicPrioBits>4</nvicPrioBits>"));
        assert!(patched.contains("<name>ADC_DAT</name>"));
        assert!(!patched.contains("<name>ADC_JDAT</name>"));
        assert!(patched.contains("<name>SEQ1</name>"));
        assert!(patched.contains("<bitOffset>30</bitOffset>"));
        assert!(patched.contains("<value>65</value>"));

        let sr_pos = patched.find("<name>GPIOx_SR</name>").unwrap();
        let sr_end = sr_pos + patched[sr_pos..].find("</register>").unwrap();
        assert!(patched[sr_pos..sr_end].contains("<addressOffset>0x08</addressOffset>"));
        assert!(!patched[sr_pos..sr_end].contains("<addressOffset>0x30</addressOffset>"));

        for timer in ["TIM2", "TIM4"] {
            let p_pos = patched.find(&format!("<name>{timer}</name>")).unwrap();
            let p_end = p_pos + patched[p_pos..].find("</peripheral>").unwrap();
            let block = &patched[p_pos..p_end];
            let ccmod3_start = block.find("<name>TIMx_CCMOD3</name>").unwrap();
            let ccmod3_end = ccmod3_start + block[ccmod3_start..].find("</register>").unwrap();
            assert!(
                block[ccmod3_start..ccmod3_end].contains("<addressOffset>0x54</addressOffset>")
            );
            let ccdat6_start = block.find("<name>TIMx_CCDAT6</name>").unwrap();
            let ccdat6_end = ccdat6_start + block[ccdat6_start..].find("</register>").unwrap();
            assert!(
                block[ccdat6_start..ccdat6_end].contains("<addressOffset>0x5c</addressOffset>")
            );
        }
    }
}
